/*
 * "Minolta processing" for negatives: the original DiMAGE Scan software's
 * auto-exposure and film-curve pipeline (DS116E MFSLib ScanSequence with AE on),
 * built from the bit-exact kernel ports in minolta_ae.c and minolta_lut.c.
 *
 * Sequence, as in the original:
 *   1. autofocus (AutoFocus, product_type = 11, sweep [-170, +170])
 *   2. AE prescan: preview-mode scan (675 dpi, 16 bit) of the whole frame at
 *      the AE base exposure (GetAEGain), colour or mono like the film
 *      (with Grain Dissolver coupled when IsDiffuserOn is true)
 *   3. AE analysis (DS116E 0x100351d0) with the scanner's shading tables as
 *      the black (dark table) and light (white gain table) reference lines,
 *      full-width (5232 px, 35 mm only)
 *   4. gains = AE gains x AE base exposure -> exposure of the final scan
 *   5. film curves from the AE result (CalLUT -> 0x10036080, fixed_curve off,
 *      product type 11) converted to final 16 bit tables (0x10036eb0)
 *   6. final scan (optionally IR-cleaned in linear space before curves), then
 *      every sample is looked up through its channel's table (ApplyLUT); gray
 *      uses table 0.
 * Colour matching (MCM with MLTF5400n.icc) is left to ColorSync / caller: the
 * result is what Minolta's "Nega Input" profile describes.
 */
#include "dse5400_internal.h"
#include "minolta_ae.h"
#include "minolta_lut.h"

#include <stdlib.h>
#include <string.h>

/* GetAEGain for the film types handled here (DS116E MFSLib 0x142dc0) */
static void ae_base_gain(dse5400_film f, double g[3])
{
    g[0] = g[1] = g[2] = 1.0;
    if (f == DSE5400_FILM_NEGATIVE_COLOR) {
        g[0] /= 0.65;
        g[1] /= 0.3;
        g[2] /= 0.2;
    }
}

/* ApplyLUT: p[c] = lut[c][p[c]] on interleaved 16 bit samples.  Float
 * samples (multi-sampling) are looked up between table entries, keeping
 * their extra precision. */
static void apply_lut(dse5400_image *im, uint16_t *const lut[3])
{
    const size_t n = (size_t)im->width * (size_t)im->height;
    const int ch = im->channels;
    if (im->bits == 32) {
        float *f = (float *)im->data;
        for (size_t i = 0; i < n; i++)
            for (int c = 0; c < ch; c++) {
                double x = f[i * (size_t)ch + (size_t)c] * 65535.0;
                x = x < 0 ? 0 : x > 65535 ? 65535 : x;
                int k = (int)x;
                if (k > 65534) k = 65534;
                double t = x - k;
                f[i * (size_t)ch + (size_t)c] =
                    (float)(((1 - t) * lut[c][k] + t * lut[c][k + 1]) / 65535.0);
            }
        return;
    }
    uint16_t *p = (uint16_t *)im->data;
    for (size_t i = 0; i < n; i++)
        for (int c = 0; c < ch; c++)
            p[i * (size_t)ch + (size_t)c] = lut[c][p[i * (size_t)ch + (size_t)c]];
}

/* Shared core: AE analysis of a prescan-sized 16-bit image taken at the AE
 * base exposure, then the final 16-bit film tables.  dark/white are the
 * scanner's shading tables [4][5400].  gain_out: final exposure. */
static int ae_and_curves(const uint16_t (*dark_tab)[SHD_W], const uint16_t (*white_tab)[SHD_W],
                         const dse5400_image *pim, int color, double gain_out[3], uint16_t *final_tab[3],
                         uint16_t *film_store, mfs_ae_result *ae_out)
{
    const int film_type = color ? MFS_FILM_COLOR_NEGA : MFS_FILM_BW_NEGA;
    const uint32_t ref_n = DSE5400_MAX_PIXELS; /* 5232 (0x1470), 35 mm only */
    const uint32_t ref_start = 0;
    uint16_t *dark = malloc((size_t)ref_n * 3 * 2), *light = malloc((size_t)ref_n * 3 * 2);
    if (!dark || !light) { free(dark); free(light); return DSE5400_ERR_NOMEM; }
    for (uint32_t i = 0; i < ref_n; i++)
        for (int c = 0; c < 3; c++) {
            dark[i * 3 + (uint32_t)c] = dark_tab[c][ref_start + i];
            light[i * 3 + (uint32_t)c] = white_tab[c][ref_start + i];
        }
    /* The original's block grid can run up to 3 lines past the last image row
     * when the AE area reaches the bottom; pad 8 lines repeating the last row. */
    const size_t row = (size_t)pim->width * (size_t)pim->channels * 2;
    uint8_t *padded = malloc(row * ((size_t)pim->height + 8));
    if (!padded) { free(dark); free(light); return DSE5400_ERR_NOMEM; }
    memcpy(padded, pim->data, row * (size_t)pim->height);
    for (int k = 0; k < 8; k++)
        memcpy(padded + row * ((size_t)pim->height + (size_t)k),
               pim->data + row * ((size_t)pim->height - 1), row);

    mfs_ae_input in;
    memset(&in, 0, sizeof in);
    in.film_type = (uint32_t)film_type;
    const int pch = pim->channels;
    for (int c = 0; c < (color ? 3 : 1); c++) {
        in.image[c] = (mfs_ae_plane){ padded + 2 * c, (uint32_t)pim->width, (uint32_t)pim->height, 2,
                                      (uint32_t)(2 * pch), (uint32_t)(2 * pch * pim->width) };
        /* reference lines are interleaved RGB; mono uses the green sample */
        const int rc = color ? c : 1;
        in.ref_dark[c] = (mfs_ae_plane){ (const uint8_t *)(dark + rc), ref_n, 1, 2, 6, 0 };
        in.ref_light[c] = (mfs_ae_plane){ (const uint8_t *)(light + rc), ref_n, 1, 2, 6, 0 };
    }
    in.area_w = (uint32_t)pim->width;
    in.area_h = (uint32_t)pim->height;
    in.product = PRODUCT_TYPE_ELITE5400;
    mfs_ae_result ae;
    memset(&ae, 0, sizeof ae);
    int r = mfs_ae_analyze(&in, &ae);
    free(padded);
    free(dark);
    free(light);
    if (r != 0) return DSE5400_ERR_SCANNER;
    /* AutoExposure: gains x AE base gain (mono: every channel from the first) */
    double base[3];
    ae_base_gain(color ? DSE5400_FILM_NEGATIVE_COLOR : DSE5400_FILM_NEGATIVE_BW, base);
    for (int c = 0; c < 3; c++) {
        ae.gain[c] *= color ? base[c] : base[1];
        gain_out[c] = color ? ae.gain[c] : ae.gain[0];
    }
    uint8_t raw[0x70];
    mfs_ae_result_to_be(&ae, raw);
    mfs_lut_params lp;
    memset(&lp, 0, sizeof lp);
    lp.film_type = film_type;
    lp.fixed_curve = 0;
    lp.product_type = PRODUCT_TYPE_ELITE5400;
    mfs_lut_ae_from_be(&lp.ae, raw);
    mfs_lut_desc film[3], fin[3];
    for (int c = 0; c < 3; c++) {
        film[c] = (mfs_lut_desc){ film_store + (size_t)c * 65536, 4, 4 };
        fin[c] = (mfs_lut_desc){ final_tab[c], 4, 4 };
    }
    mfs_lut_state st;
    memset(&st, 0, sizeof st);
    if (mfs_lut_film_curve(&lp, film, &st) != 0) return DSE5400_ERR_SCANNER;
    for (int c = 0; c < (color ? 3 : 1); c++)
        if (mfs_lut_convert(&film[c], &fin[c]) != 0) return DSE5400_ERR_SCANNER;
    if (ae_out) *ae_out = ae;
    return DSE5400_OK;
}

static void to8(dse5400_image *img)
{
    size_t n = (size_t)img->width * (size_t)img->height * (size_t)img->channels;
    for (size_t i = 0; i < n; i++) img->data[i] = (uint8_t)(((uint16_t *)img->data)[i] >> 8);
    img->bits = 8;
    img->stride = (size_t)img->width * (size_t)img->channels;
}

/* the frame under the lens, or -1 */
static int current_frame(dse5400 *s)
{
    dse5400_holder_info h;
    return dse5400_get_holder(s, &h) == DSE5400_OK ? h.current_frame : -1;
}

/* remember an AE result for the current frame (Minolta preview -> scan) */
static void cache_store(dse5400 *s, int frame, dse5400_film film, const double gain[3], const mfs_ae_result *ae,
                        uint16_t *const tab[3])
{
    if (!s->ae_cache.tab) s->ae_cache.tab = malloc((size_t)3 * 65536 * sizeof *s->ae_cache.tab);
    if (!s->ae_cache.tab || frame < 0) { s->ae_cache.valid = 0; return; }
    for (int c = 0; c < 3; c++) {
        memcpy(s->ae_cache.tab + (size_t)c * 65536, tab[c], 65536 * sizeof *s->ae_cache.tab);
        s->ae_cache.gain[c] = gain[c];
        s->ae_cache.black[c] = ae->ch[c].dark;
    }
    s->ae_cache.frame = frame;
    s->ae_cache.film = (int)film;
    s->ae_cache.holder = s->holder_type;
    s->ae_cache.valid = 1;
}

static int cache_hit(dse5400 *s, int frame, dse5400_film film)
{
    return s->ae_cache.valid && frame >= 0 && s->ae_cache.frame == frame && s->ae_cache.film == (int)film &&
           s->ae_cache.holder == s->holder_type;
}

/* AE prescan parameters: preview mode, 675 dpi, 16 bit, whole frame, AE base exposure */
static dse5400_scan_params prescan_params(const dse5400_scan_params *p)
{
    dse5400_scan_params pre = *p;
    int gd = dse5400_gd_effective(p);
    pre.preview = 1;
    pre.dpi = DSE5400_PREVIEW_DPI;
    pre.bits = 16;
    pre.raw = 0;
    pre.float_out = 0;
    pre.multi_sample = 1;
    pre.ir_mode = DSE5400_IR_OFF;
    pre.ir_capture_only = 0;
    pre.ir_keep_raw = 0;
    pre.gd_mode = gd ? DSE5400_GD_ON : DSE5400_GD_OFF;
    pre.x = pre.y = pre.w = pre.h = 0;
    double base[3];
    ae_base_gain(p->film, base);
    for (int c = 0; c < 3; c++) pre.exposure[c] = base[c];
    return pre;
}

int dse5400_preview_minolta(dse5400 *s, const dse5400_scan_params *sp, dse5400_image *img, dse5400_minolta_info *info,
                            dse5400_progress_fn cb, void *ud)
{
    memset(img, 0, sizeof *img);
    if (info) memset(info, 0, sizeof *info);
    if (sp->film != DSE5400_FILM_NEGATIVE_COLOR && sp->film != DSE5400_FILM_NEGATIVE_BW) return DSE5400_ERR_PARAM;
    const int color = sp->film == DSE5400_FILM_NEGATIVE_COLOR;
    dse5400_scan_params p = *sp;
    int r;
    if (p.frame > 0) {
        if (cb) cb(ud, "moving to frame", -1);
        if ((r = dse5400_select_frame(s, p.frame))) return r;
        p.frame = 0;
    }
    if (p.focus == DSE5400_FOCUS_AUTO) {
        int best = 0;
        if ((r = dse5400_autofocus(s, &p, &best, cb, ud))) return r;
        p.focus = best;
    }
    dse5400_scan_params pre = prescan_params(&p);
    if (cb) cb(ud, "preview (Minolta processing)", -1);
    if ((r = dse5400_scan(s, &pre, img, cb, ud))) return r;

    uint16_t *tabs = malloc((size_t)6 * 65536 * sizeof *tabs);
    if (!tabs) { dse5400_image_free(img); return DSE5400_ERR_NOMEM; }
    uint16_t *final_tab[3] = { tabs + 3 * 65536, tabs + 4 * 65536, tabs + 5 * 65536 };
    double gain[3], base[3];
    mfs_ae_result ae;
    const uint16_t (*dtab)[SHD_W] = (const uint16_t (*)[SHD_W])(pre.gd_mode == DSE5400_GD_ON ? s->dark_diffuser : s->dark);
    const uint16_t (*wtab)[SHD_W] = (const uint16_t (*)[SHD_W])(pre.gd_mode == DSE5400_GD_ON ? s->white_diffuser : s->white);
    r = ae_and_curves(dtab, wtab, img, color, gain, final_tab, tabs, &ae);
    if (r) {
        free(tabs);
        dse5400_image_free(img);
        return r == DSE5400_ERR_NOMEM ? r : DSE5400_ERR_SCANNER;
    }
    cache_store(s, current_frame(s), p.film, gain, &ae, final_tab);
    ae_base_gain(p.film, base);
    const int ch = img->channels;
    const size_t n = (size_t)img->width * (size_t)img->height;
    uint16_t *px = (uint16_t *)img->data;
    for (int c = 0; c < ch; c++) {
        const double k = gain[color ? c : 0] / base[color ? c : 1];
        for (size_t i = 0; i < n; i++) {
            double v = px[i * (size_t)ch + (size_t)c] * k;
            px[i * (size_t)ch + (size_t)c] = final_tab[c][(uint16_t)(v > 65535 ? 65535 : v + 0.5)];
        }
    }
    free(tabs);
    if (sp->dpi > 0 && sp->dpi < DSE5400_PREVIEW_DPI) {
        int dw = img->width * sp->dpi / DSE5400_PREVIEW_DPI;
        int dh = img->height * sp->dpi / DSE5400_PREVIEW_DPI;
        uint8_t *rs = dse5400_resample16(px, img->width, img->height, ch, dw > 0 ? dw : 1, dh > 0 ? dh : 1);
        if (rs) {
            free(img->data);
            img->data = rs;
            img->width = dw > 0 ? dw : 1;
            img->height = dh > 0 ? dh : 1;
            img->stride = (size_t)img->width * (size_t)ch * 2;
            img->dpi = sp->dpi;
        }
    }
    if (sp->bits == 8) to8(img);
    img->minolta = 1;
    dse5400_logf(s, 1, "Minolta AE: exposure %.3f/%.3f/%.3f", gain[0], gain[1], gain[2]);
    if (info) {
        for (int c = 0; c < 3; c++) {
            info->exposure[c] = gain[c];
            info->black_level[c] = ae.ch[c].dark;
        }
        info->focus = p.focus;
    }
    return DSE5400_OK;
}

int dse5400_scan_minolta(dse5400 *s, const dse5400_scan_params *sp, dse5400_image *img, dse5400_minolta_info *info,
                         dse5400_progress_fn cb, void *ud)
{
    return dse5400_scan_minolta_hdr(s, sp, 0, img, info, NULL, cb, ud);
}

int dse5400_scan_minolta_hdr(dse5400 *s, const dse5400_scan_params *sp, double ev, dse5400_image *img,
                             dse5400_minolta_info *info, dse5400_hdr_info *hdr, dse5400_progress_fn cb, void *ud)
{
    memset(img, 0, sizeof *img);
    if (info) memset(info, 0, sizeof *info);
    if (hdr) memset(hdr, 0, sizeof *hdr);
    if (ev < 0 || ev > 6 || (ev > 0 && sp->preview)) return DSE5400_ERR_PARAM;
    if (sp->film != DSE5400_FILM_NEGATIVE_COLOR && sp->film != DSE5400_FILM_NEGATIVE_BW) return DSE5400_ERR_PARAM;
    const int color = sp->film == DSE5400_FILM_NEGATIVE_COLOR;
    dse5400_scan_params p = *sp;
    int r;

    /* 1. frame and focus first, so prescan and final scan share them */
    if (p.frame > 0) {
        if (cb) cb(ud, "moving to frame", -1);
        if ((r = dse5400_select_frame(s, p.frame))) return r;
        p.frame = 0;
    }
    if (p.focus == DSE5400_FOCUS_AUTO) {
        int best = 0;
        if ((r = dse5400_autofocus(s, &p, &best, cb, ud))) return r;
        p.focus = best;
    }

    uint16_t *tabs = malloc((size_t)6 * 65536 * sizeof *tabs);
    if (!tabs) return DSE5400_ERR_NOMEM;
    uint16_t *final_tab[3] = { tabs + 3 * 65536, tabs + 4 * 65536, tabs + 5 * 65536 };
    double gain[3];
    int black[3];
    const int frame = current_frame(s);
    if (cache_hit(s, frame, p.film)) {
        for (int c = 0; c < 3; c++) {
            memcpy(final_tab[c], s->ae_cache.tab + (size_t)c * 65536, 65536 * sizeof *tabs);
            gain[c] = s->ae_cache.gain[c];
            black[c] = s->ae_cache.black[c];
        }
        dse5400_logf(s, 1, "Minolta AE: exposure %.3f/%.3f/%.3f (from the preview)", gain[0], gain[1], gain[2]);
    } else {
        /* 2. AE prescan */
        dse5400_scan_params pre = prescan_params(&p);
        if (cb) cb(ud, "Minolta auto-exposure prescan", -1);
        dse5400_image pim;
        if ((r = dse5400_scan(s, &pre, &pim, cb, ud))) { free(tabs); return r; }

        /* 3.-5. AE analysis and film curves */
        mfs_ae_result ae;
        const uint16_t (*dtab)[SHD_W] = (const uint16_t (*)[SHD_W])(pre.gd_mode == DSE5400_GD_ON ? s->dark_diffuser : s->dark);
        const uint16_t (*wtab)[SHD_W] = (const uint16_t (*)[SHD_W])(pre.gd_mode == DSE5400_GD_ON ? s->white_diffuser : s->white);
        r = ae_and_curves(dtab, wtab, &pim, color, gain, final_tab, tabs, &ae);
        dse5400_image_free(&pim);
        if (r) {
            free(tabs);
            dse5400_logf(s, 1, "Minolta auto-exposure / film curve computation failed");
            s->last_error = AVE_GENERIC;
            return r == DSE5400_ERR_NOMEM ? r : DSE5400_ERR_SCANNER;
        }
        for (int c = 0; c < 3; c++) black[c] = ae.ch[c].dark;
        cache_store(s, frame, p.film, gain, &ae, final_tab);
        dse5400_logf(s, 1, "Minolta AE: exposure %.3f/%.3f/%.3f", gain[0], gain[1], gain[2]);
    }

    /* 6. final scan at the AE exposure (HDR: plus a brighter second pass,
     * merged), then the film curves */
    dse5400_scan_params fp = p;
    fp.preview = 0;
    fp.bits = 16;
    fp.float_out = sp->float_out;
    fp.raw = 0;
    for (int c = 0; c < 3; c++) fp.exposure[c] = gain[c];
    r = ev > 0 ? dse5400_scan_hdr(s, &fp, ev, img, hdr, cb, ud) : dse5400_scan(s, &fp, img, cb, ud);
    if (r) { free(tabs); return r; }
    if (s->enhance) {
        dse5400_enhance_params ep = *s->enhance;
        ep.samples = fp.multi_sample;
        ep.hdr = ev > 0;
        if (cb) cb(ud, "experimental processing", -1);
        if ((r = dse5400_enhance(img, &ep, &s->enhance_info))) { free(tabs); dse5400_image_free(img); return r; }
    }
    if (cb) cb(ud, "applying film curves", -1);
    apply_lut(img, final_tab);
    free(tabs);
    if (sp->bits == 8 && img->bits == 16) to8(img);
    img->minolta = 1;
    if (info) {
        for (int c = 0; c < 3; c++) info->exposure[c] = gain[c];
        info->focus = p.focus;
        for (int c = 0; c < 3; c++) info->black_level[c] = black[c];
    }
    return DSE5400_OK;
}

/* Offline variant for an existing raw (linear, uninverted) negative scan.
 * Reads the normal shading cache written by "dse5400 init" (DoSetupV4). */
int dse5400_minolta_convert(const dse5400_image *in, dse5400_film film, const double in_exposure[3],
                            dse5400_image *out, dse5400_minolta_info *info)
{
    memset(out, 0, sizeof *out);
    if (info) memset(info, 0, sizeof *info);
    if (film != DSE5400_FILM_NEGATIVE_COLOR && film != DSE5400_FILM_NEGATIVE_BW) return DSE5400_ERR_PARAM;
    if (in->bits != 16 || (in->channels != 1 && in->channels != 3)) return DSE5400_ERR_PARAM;
    const int color = film == DSE5400_FILM_NEGATIVE_COLOR;
    if (color && in->channels != 3) return DSE5400_ERR_PARAM;
    for (int c = 0; c < 3; c++) if (!(in_exposure[c] > 0)) return DSE5400_ERR_PARAM;

    static uint16_t dark[SHD_CH][SHD_W], white[SHD_CH][SHD_W];
    char path[1024];
    FILE *f;
    dse5400_support_path("darkAvgofNormal.bin", path, sizeof path);
    if (!(f = fopen(path, "rb")) || fread(dark, 1, sizeof dark, f) != sizeof dark) {
        if (f) fclose(f);
        return DSE5400_ERR_IO;
    }
    fclose(f);
    dse5400_support_path("whiteAvgofNormal.bin", path, sizeof path);
    if (!(f = fopen(path, "rb")) || fread(white, 1, sizeof white, f) != sizeof white) {
        if (f) fclose(f);
        return DSE5400_ERR_IO;
    }
    fclose(f);

    double base[3];
    ae_base_gain(film, base);
    const int ich = in->channels, och = color ? 3 : 1;
    const int k = in->dpi > DSE5400_PREVIEW_DPI ? (in->dpi + DSE5400_PREVIEW_DPI / 2) / DSE5400_PREVIEW_DPI : 1;
    dse5400_image pim;
    memset(&pim, 0, sizeof pim);
    pim.width = in->width / k;
    pim.height = in->height / k;
    pim.channels = och;
    pim.bits = 16;
    pim.dpi = DSE5400_PREVIEW_DPI;
    pim.stride = (size_t)pim.width * (size_t)och * 2;
    pim.digital_gain[0] = pim.digital_gain[1] = pim.digital_gain[2] = 1.0;
    pim.raw_gain[0] = pim.raw_gain[1] = pim.raw_gain[2] = 1.0;
    pim.data = malloc(pim.stride * (size_t)pim.height);
    if (!pim.data) return DSE5400_ERR_NOMEM;
    const uint16_t *src = (const uint16_t *)in->data;
    for (int y = 0; y < pim.height; y++)
        for (int x = 0; x < pim.width; x++)
            for (int c = 0; c < och; c++) {
                const int sc = ich == 3 ? (color ? c : 1) : 0;
                uint64_t sum = 0;
                for (int yy = 0; yy < k; yy++)
                    for (int xx = 0; xx < k; xx++)
                        sum += src[((size_t)(y * k + yy) * (size_t)in->width + (size_t)(x * k + xx)) * (size_t)ich + (size_t)sc];
                double v = (double)sum / (k * k) * (base[color ? c : 1] / in_exposure[color ? c : 1]);
                ((uint16_t *)pim.data)[((size_t)y * (size_t)pim.width + (size_t)x) * (size_t)och + (size_t)c] =
                    (uint16_t)(v > 65535 ? 65535 : v + 0.5);
            }

    uint16_t *tabs = malloc((size_t)6 * 65536 * sizeof *tabs);
    if (!tabs) { free(pim.data); return DSE5400_ERR_NOMEM; }
    uint16_t *final_tab[3] = { tabs + 3 * 65536, tabs + 4 * 65536, tabs + 5 * 65536 };
    double gain[3];
    mfs_ae_result ae;
    int r = ae_and_curves((const uint16_t (*)[SHD_W])dark, (const uint16_t (*)[SHD_W])white,
                          &pim, color, gain, final_tab, tabs, &ae);
    free(pim.data);
    if (r) { free(tabs); return r; }

    *out = *in;
    out->ir = NULL;
    out->ir_mask = NULL;
    out->channels = och;
    out->bits = 16;
    out->stride = (size_t)in->width * (size_t)och * 2;
    out->data = malloc(out->stride * (size_t)in->height);
    if (!out->data) { free(tabs); return DSE5400_ERR_NOMEM; }
    uint16_t *dst = (uint16_t *)out->data;
    const size_t n = (size_t)in->width * (size_t)in->height;
    for (int c = 0; c < och; c++) {
        const int sc = ich == 3 ? (color ? c : 1) : 0;
        const double scale = gain[color ? c : 0] / in_exposure[color ? c : 1];
        for (size_t i = 0; i < n; i++) {
            double v = src[i * (size_t)ich + (size_t)sc] * scale;
            uint16_t s16 = (uint16_t)(v > 65535 ? 65535 : v + 0.5);
            dst[i * (size_t)och + (size_t)c] = final_tab[c][s16];
        }
    }
    free(tabs);
    if (info) {
        for (int c = 0; c < 3; c++) info->exposure[c] = gain[c];
        for (int c = 0; c < 3; c++) info->black_level[c] = ae.ch[c].dark;
    }
    return DSE5400_OK;
}
