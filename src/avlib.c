/*
 * Port of the "AVI" scanner library linked into DS116E MFSBaseLib
 * (Minolta DiMAGE Scan Elite 5400, Model 2890, FS-V4, product_type = 11).
 *
 * Every function here corresponds to its PowerPC counterpart in DS116E
 * MFSBaseLib (InitializeDriver, GetScannerAbilityEx, DoSetupV4,
 * SetScanParameterV4, SetScanParameterEx, SendAsicShaddingData,
 * DarkCalibrationV4, StartScan, ReadScan, GetUnpackData,
 * ExtractMultiScanWithIR, DoExtractRGBData, CorrectIRShd, ReadPushButton,
 * InternalDownLoadFirmware).
 */
#include "dse5400_internal.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>

#define ticks_now av_now_ticks

/* double -> unsigned conversion matching PowerPC helper */
static uint32_t d2u(double d)
{
    if (!(d > 0)) return 0;
    if (d >= 4294967295.0) return 0xffffffffu;
    return (uint32_t)d;
}

/* ------------------------------------------------------------------ setup */

/* InitializeDriver */
int avl_initialize_driver(dse5400 *s)
{
    s->ae_override[0] = s->ae_override[1] = s->ae_override[2] = 0.0;
    s->busy = 0;
    s->first_init = 1;
    s->state = 0;
    s->speed_mode = 1;
    s->ir_mode = 0;
    s->cal_mode = 3; /* CBaseMethod2890 / FS-V4: 4-channel RGBI shading */
    s->load_cache = 1;
    s->xsub = 1;
    s->ulx5400 = 0;
    s->double_clock = 0;
    s->first_line_pending = 0;
    s->dark_phase = 0;
    s->dark_only = 0;
    for (int i = 0; i < 4; i++) s->white_target[i] = 64000;
    s->gain_code[0] = 0x19; /* CBaseMethod2890::GetGainCode [0x11c630] */
    s->gain_code[1] = 0x19;
    s->gain_code[2] = 0x19;
    s->base_unit = 300;
    s->last_focus = -150; /* initial value 0xff6a */
    s->ir_crosstalk_k = 0.0;
    return 1;
}

/* GetScannerAbilityEx [0x126f54..0x12791c]: parse the 96-byte INQUIRY answer. */
int avl_get_scanner_ability(dse5400 *s)
{
    if (!s->first_init && !av_is_ready(s, 0x168)) return 0;
    uint8_t q[96] = { 0 };
    if (!av_inquiry(s, q)) return 0;
    memcpy(s->inquiry, q, sizeof q);

    ability_t a;
    memset(&a, 0, sizeof a);
    a.flags2 = 0xfa716bff;
    const int ext = (q[39] & 4) != 0;
    if (ext) {
        if (q[50] & 0x10) s->caps |= 0x002;
        if (q[51] & 0x04) s->caps |= 0x001;
        if (q[51] & 0x01) s->caps |= 0x008;
        if (q[52] & 0x02) s->caps |= 0x040;
        if (q[93] & 0x80) s->caps |= 0x020;
        if (q[93] & 0x20) s->caps |= 0x100;
        if (q[93] & 0x40) s->caps |= 0x400;
        if (q[52] & 0x01) s->caps |= 0x080;
        a.f7a = 0; a.f7c = 0;
    }
    memcpy(a.vendor, q + 8, 16);
    memcpy(a.product, q + 16, 8);
    memcpy(a.revision, q + 32, 4);
    s->scanner_type = q[91];
    if (s->scanner_type == 3) { s->cal_mode = 1; s->ir_mode = 0; }
    else if (s->scanner_type == 6) s->cal_mode = 3;
    /* product_type == 0x0b (DS Elite5400 / FS-V4) forces cal_mode = 3 [0x1271b8] */
    s->cal_mode = 3;
    a.f62 = 0xe0;
    a.flags = 0x10000;
    if (!(q[39] & 0x80)) a.flags |= 0x1 | 0x4;
    if (q[39] & 0x40) a.flags |= 0x100000 | 0x200000;
    if (ext) {
        if (q[50] & 0x80) { a.flags |= 0x10000000; a.flags2 |= 0x100000 | 0x200000; }
        if (a.flags & 4) { a.f7a = be16(q + 77); a.f7c = be16(q + 79); a.flags2 |= 0x1000000; }
        if (q[50] & 0x40) a.flags |= 0x800000;
        if (!(q[50] & 0x08)) a.flags |= 0x400000 | 0x40000 | 0x80000;
        else a.flags &= ~0x400000u;
        if (q[50] & 0x04) a.flags |= 0x1000000;
        if (q[50] & 0x02) a.flags |= 0x2000000;
        if (q[50] & 0x01) a.flags |= 0x4000000;
        if (q[51] & 0x80) a.flags |= 0x2;
        if (q[51] & 0x40) a.flags |= 0x200;
        if (q[51] & 0x20) a.flags |= 0x100;
        if (q[51] & 0x10) a.flags |= 0x20000000;
        if (q[52] & 0x80) a.flags |= 0x10;
        if (q[52] & 0x01) { a.f76 |= 4; s->caps |= 0x80; }
        if (q[52] & 0x40) a.flags |= 0x80;
        a.f76 |= 0x10;
        if (be16(q + 87) == 0xffff) a.flags |= 0x400;
        a.shading_target = be16(q + 75);
    }
    s->optical_res = (uint16_t)(q[37] * 100);
    a.optical = s->optical_res;
    if (ext) { a.optical = be16(q + 89); s->optical_res = a.optical; }
    a.max_x = a.max_y = (uint16_t)(q[38] * 100);
    if (q[39] & 0x20) { a.max_x = be16(q + 40); a.max_y = be16(q + 42); }
    a.max_x2 = a.max_y2 = (uint16_t)(q[38] * 100);
    if (q[39] & 0x20) { a.max_x2 = be16(q + 44); a.max_y2 = be16(q + 46); }
    if (a.max_x2 < a.optical) a.max_x = a.max_y = a.max_x2 = a.max_y2 = a.optical;
    a.f62 = 0xa0;
    if ((q[36] & 0x70) == 0x20) a.f62 |= 0x20 | 0x80;
    else if ((q[36] & 0x70) == 0) a.f62 |= 0x80;
    if ((q[36] & 7) == 1) s->caps |= 0x800; else s->caps &= ~0x800u;
    a.f64 = ext ? q[62] : 0x80;
    if (!(q[36] & 8)) { a.f64 |= 0x80; if (q[36] & 0x80) a.f64 |= 0x20; }
    else { a.f64 |= 0xff7f; if (q[36] & 0x80) a.f64 |= 0x40; }
    a.f68 = ext ? q[60] : 0xc0;
    a.f69 = ext ? q[61] : 0x90;
    a.f6a = ext ? q[63] : 5;
    a.f6b = ext ? q[64] : 1;
    a.align_lineart = 8; a.align_gray = 1; a.align_color = 4; a.f6f = 0x20; a.f70 = 0x20;
    if (ext && q[54] != 1) {
        a.align_lineart = q[57];
        a.align_gray = q[55];
        a.f71 = q[56];
        a.align_color = q[54];
        a.f6f = q[58];
        a.f70 = q[59];
    }
    s->line_distance = 0;
    if (q[50] & 0x20) { s->line_distance = 0x11; s->caps |= 0x10; }
    if (ext) {
        if (!(q[50] & 0x20)) s->b200 = 0x10;
        else { s->line_distance = (uint16_t)(q[53] + 1); s->b200 = q[53]; }
    }
    a.max_pixels = be16(q + 81);
    a.max_lines = be16(q + 83);
    if (s->caps & 0x80) {
        uint8_t nvm[0x80];
        if (av_read(s, DT_NVM, sizeof nvm, nvm)) {
            uint16_t w = be16(nvm + 0x14);
            dse5400_logf(s, 2, "NVM word 0x14 = %u", w);
            /* [0x127894..0x127908]: if mapped value != 2, clear 0x00200000 */
            int mapped = (w == 0) ? 0 : (w == 1) ? 1 : (w == 2) ? 2 : 0;
            if (mapped != 2) a.flags &= ~0x00200000u;
        }
    }
    s->ab = a;
    s->ability_valid = 1;
    dse5400_logf(s, 2, "ability: optical %u dpi, caps 0x%x, flags 0x%x, f64 0x%x, align %u/%u/%u, type %d, cal_mode %d",
                 a.optical, s->caps, a.flags, a.f64, a.align_lineart, a.align_gray, a.align_color,
                 s->scanner_type, s->cal_mode);
    return 1;
}

/* ReadCaliFormat [0x133ef0..0x133fec]: READ 0x60, 42 bytes (0x2a) on FS-V4. */
int avl_get_calibration_format(dse5400 *s, uint8_t fmt[CAL_FMT_LEN])
{
    if (!av_is_ready(s, 0x168)) return 0;
    memset(fmt, 0, CAL_FMT_LEN);
    if (!av_read(s, DT_CALIB_FORMAT, CAL_FMT_LEN, fmt)) return 0;
    memcpy(s->cal_fmt_raw, fmt, CAL_FMT_LEN);
    dse5400_logf(s, 2, "calibration format (42 B): %u px, %u B/ch, %u lines, flags %02x, ability %02x, "
                 "white %u/%u/%u dark %u/%u/%u exp %u/%u/%u max %u min %u extra %u/%u/%u/%u",
                 be16(fmt), fmt[2], fmt[3], fmt[4], fmt[5],
                 be16(fmt + 9), be16(fmt + 11), be16(fmt + 13),
                 be16(fmt + 15), be16(fmt + 17), be16(fmt + 19),
                 le16(fmt + 21), le16(fmt + 23), le16(fmt + 25),
                 le16(fmt + 27), le16(fmt + 29),
                 le16(fmt + 0x21), le16(fmt + 0x23), le16(fmt + 0x25), fmt[0x27]);
    return 1;
}

/* ResetToInitialState: SEND 0x92 */
int avl_reset_to_initial_state(dse5400 *s, uint8_t mode)
{
    uint8_t b[8] = { mode > 3 ? 3 : mode };
    return av_send(s, DT_RESET, 0, 8, b);
}

/* ----------------------------------------------------- multi-bank shading cache
 * DS116E MFSBaseLib [0x241b18] persists six 0xa8c0-byte (4 x 5400 x 2) banks:
 *   darkAvgofNormal.bin, darkAvgofDoubleClock.bin, darkAvgofDiffuser.bin,
 *   whiteAvgofNormal.bin, whiteAvgofDoubleClock.bin, whiteAvgofDiffuser.bin */
static void cache_path(char *out, size_t n, const char *name)
{
    dse5400_support_path(name, out, n);
}

static int no_cache(void)
{
    const char *e = getenv("DSE5400_NO_CACHE");
    return e && *e && strcmp(e, "0");
}

static void save_raw(dse5400 *s, const char *name, const void *data, size_t n)
{
    char dir[1024], path[1024];
    if (no_cache()) return;
    cache_path(dir, sizeof dir, "");
    for (char *q = dir + 1; *q; q++)
        if (*q == '/') { *q = 0; mkdir(dir, 0755); *q = '/'; }
    mkdir(dir, 0755);
    cache_path(path, sizeof path, name);
    FILE *f = fopen(path, "wb");
    if (!f) return;
    fwrite(data, 1, n, f);
    fclose(f);
    dse5400_logf(s, 3, "saved %s (%zu B)", path, n);
}

static int read_raw(const char *name, void *data, size_t n)
{
    char path[1024];
    if (no_cache()) return 0;
    cache_path(path, sizeof path, name);
    FILE *f = fopen(path, "rb");
    if (!f) return 0;
    size_t r = fread(data, 1, n, f);
    fclose(f);
    return r == n;
}

/* CheckScannerStatus [0x138260..0x138618] */
int avl_check_scanner_state(dse5400 *s, int what, uint8_t *state)
{
    if (what == 1) {
        if (*state >= 4) return 0;
        s->state = *state;
        return 1;
    }
    if (what != 2) return 0;
    uint8_t fmt[CAL_FMT_LEN];
    if (!avl_get_calibration_format(s, fmt)) return 0;
    switch (fmt[4]) {
    case 1: *state = 0; s->load_cache = 0; break;
    case 2: *state = 3; break;
    case 3: *state = 2; break;
    case 4: *state = 4; break;
    default: *state = 2; break;
    }
    s->state = *state;
    if (s->load_cache) {
        int ok = read_raw("darkAvgofNormal.bin", s->dark, sizeof s->dark) &&
                 read_raw("darkAvgofDoubleClock.bin", s->dark_dblclk, sizeof s->dark_dblclk) &&
                 read_raw("darkAvgofDiffuser.bin", s->dark_diffuser, sizeof s->dark_diffuser) &&
                 read_raw("whiteAvgofNormal.bin", s->white, sizeof s->white) &&
                 read_raw("whiteAvgofDoubleClock.bin", s->white_dblclk, sizeof s->white_dblclk) &&
                 read_raw("whiteAvgofDiffuser.bin", s->white_diffuser, sizeof s->white_diffuser);
        if (!ok) {
            *state = 3;
            return 1;
        }
        s->load_cache = 0;
        s->have_shading = 1;
        s->white_target[0] = (uint16_t)(be16(fmt + 9) << 8);
        s->white_target[1] = (uint16_t)(be16(fmt + 11) << 8);
        s->white_target[2] = (uint16_t)(be16(fmt + 13) << 8);
        s->white_target[3] = (uint16_t)(be16(fmt + 9) << 8);
        dse5400_logf(s, 2, "loaded all 6 cached FS-V4 shading banks");
    }
    return 1;
}

/* FindScanner */
int avl_find_scanner(dse5400 *s)
{
    uint8_t fmt[CAL_FMT_LEN];
    if (!avl_get_calibration_format(s, fmt)) return 0;
    s->white_target[0] = be16(fmt + 9);
    s->white_target[1] = be16(fmt + 11);
    s->white_target[2] = be16(fmt + 13);
    s->white_target[3] = be16(fmt + 9);
    return 1;
}

/* ---------------------------------------------------------------- warm up */

/* MyGetRawDataInfo [0x122ac4]: READ 0x70 is 42 bytes (ReadCaliFormat) on FS-V4. */
static int get_raw_data_info(dse5400 *s, uint16_t *avg0)
{
    uint8_t light = 0, info[CAL_FMT_LEN];
    if (!av_read(s, DT_LIGHT_STATUS, 1, &light)) return 0;
    if (!av_read(s, DT_RAW_INFO, sizeof info, info)) return 0;
    uint32_t pixels = be16(info), channels = info[2], lines = info[3];
    if (info[5] & 8) { pixels *= 3; lines /= 3; }
    uint32_t size = lines * pixels * channels;
    if (!size || !channels) { *avg0 = 0; return 1; }
    uint8_t *raw = malloc(size);
    if (!raw) { s->last_error = AVE_NOMEM; return 0; }
    if (!av_read(s, DT_RAW_LINE, size, raw)) { free(raw); return 0; }
    uint32_t sum = 0;
    for (uint32_t i = 0; i < pixels; i++) sum += raw[i * channels];
    *avg0 = (uint16_t)(uint8_t)(sum / pixels);
    free(raw);
    return 1;
}

/* GetLightStatus */
static int get_light_status(dse5400 *s, uint8_t *st)
{
    if (!av_read(s, DT_LIGHT_STATUS, 1, st)) return 0;
    if (*st < 4) {
        if (*st > 1) *st = 3;
    } else if (*st < 6) {
        s->last_error = AVE_LAMP;
        return 0;
    }
    return 1;
}

/* WarmUpCheck with cancellation check (Audit Fix #11). */
static int warm_up_check(dse5400 *s, dse5400_progress_fn cb, void *ud)
{
    unsigned t0 = ticks_now();
    uint8_t st = 0;
    do {
        if (dse5400i_should_cancel(s)) { s->last_error = AVE_CANCELLED; return 0; }
        if (!get_light_status(s, &st)) return 0;
        if (ticks_now() - t0 > 0x1c20) return 0;
        if (st == 3) {
            if (cb) cb(ud, "warming up lamp", (ticks_now() - t0) / (double)0x1c20);
            av_delay_ticks(30);
        }
    } while (st == 3);
    uint16_t prev, cur;
    if (!get_raw_data_info(s, &prev)) return 0;
    for (;;) {
        for (unsigned w = ticks_now(); ticks_now() - w < 0x259;) {
            if (dse5400i_should_cancel(s)) { s->last_error = AVE_CANCELLED; return 0; }
            if (cb) cb(ud, "stabilizing lamp", (ticks_now() - t0) / (double)0x1c21);
            av_delay_ticks(30);
        }
        if (!get_raw_data_info(s, &cur)) return 0;
        unsigned ratio;
        if (cur == 0 || prev == 0) ratio = 1;
        else if (cur < prev) ratio = cur * 100u / prev;
        else ratio = prev * 100u / cur;
        dse5400_logf(s, 2, "lamp stability %u -> %u (%u%%)", prev, cur, ratio);
        if (ratio > 0x61) return 1;
        prev = cur;
        if (ticks_now() - t0 >= 0x1c21) return 1;
    }
}

/* ------------------------------------------- IR & multi-sample line helpers */

/* ExtractMultiScanWithIR [0x1268e0]:
 * Input : 3 * r29 bytes (nl lines x [IR, RGB pass 1, RGB pass 2] of slb B each)
 * Output: 2 * r29 bytes (nl lines x [IR, avg(RGB1, RGB2)] of slb B each)
 * Samples are already in host byte order (le16-swapped for 16-bit). */
static void extract_multi_scan_with_ir(const dse5400 *s, const uint8_t *raw3, uint8_t *out2,
                                       uint32_t r29, uint16_t slb)
{
    if (!slb) return;
    const uint32_t nl = r29 / slb;
    if (s->is16) {
        const uint32_t half_words = slb / 2u;
        for (uint32_t y = 0; y < nl; y++) {
            const uint16_t *ir_in   = (const uint16_t *)(raw3 + (size_t)y * 3u * slb);
            const uint16_t *rgb1_in = (const uint16_t *)(raw3 + (size_t)y * 3u * slb + slb);
            const uint16_t *rgb2_in = (const uint16_t *)(raw3 + (size_t)y * 3u * slb + 2u * slb);
            uint16_t *ir_out  = (uint16_t *)(out2 + (size_t)y * 2u * slb);
            uint16_t *rgb_out = (uint16_t *)(out2 + (size_t)y * 2u * slb + slb);
            memcpy(ir_out, ir_in, (size_t)half_words * 2u);
            for (uint32_t k = 0; k < half_words; k++)
                rgb_out[k] = (uint16_t)(((uint32_t)rgb1_in[k] + (uint32_t)rgb2_in[k]) >> 1);
        }
    } else {
        for (uint32_t y = 0; y < nl; y++) {
            const uint8_t *ir_in   = raw3 + (size_t)y * 3u * slb;
            const uint8_t *rgb1_in = raw3 + (size_t)y * 3u * slb + slb;
            const uint8_t *rgb2_in = raw3 + (size_t)y * 3u * slb + 2u * slb;
            uint8_t *ir_out  = out2 + (size_t)y * 2u * slb;
            uint8_t *rgb_out = out2 + (size_t)y * 2u * slb + slb;
            memcpy(ir_out, ir_in, slb);
            for (uint32_t k = 0; k < slb; k++)
                rgb_out[k] = (uint8_t)(((unsigned)rgb1_in[k] + (unsigned)rgb2_in[k]) >> 1);
        }
    }
}

/* DoExtractRGBData [0x11e190..0x11e540]:
 * Input : nl lines x [Half 0: IR, Half 1: RGB (or gray)] of slb bytes each.
 * Output: nl lines x [R, G, B, IR] (4/3 * slb) when ch == 3,
 *         or [G, IR] (2 * slb) when ch == 1.
 * Applies 1-line RGB delay when s->double_clock != 0 (xres > 1350 && !cal). */
static void do_extract_rgb_data(dse5400 *s, const uint8_t *in2, uint8_t *out,
                                uint32_t nl, uint16_t slb, unsigned ch, uint8_t *prev_rgb)
{
    if (!nl || !slb) return;
    const uint32_t bpc = s->is16 ? 2u : 1u;
    const uint32_t samples = slb / bpc;
    const uint32_t out_lb = (ch == 3) ? ((slb / 3u) * 4u) : (slb * 2u);

    for (uint32_t y = 0; y < nl; y++) {
        const uint8_t *ir_line  = in2 + (size_t)y * 2u * slb;
        const uint8_t *rgb_line;
        if (!s->double_clock) {
            rgb_line = in2 + (size_t)y * 2u * slb + slb;
        } else if (y == 0) {
            if (s->first_line_pending) {
                rgb_line = in2 + slb;
                s->first_line_pending = 0;
            } else if (prev_rgb) {
                rgb_line = prev_rgb;
            } else {
                rgb_line = in2 + slb;
            }
        } else {
            rgb_line = in2 + (size_t)(y - 1u) * 2u * slb + slb;
        }
        uint8_t *dst = out + (size_t)y * out_lb;
        if (s->is16) {
            const uint16_t *rgbw = (const uint16_t *)rgb_line;
            const uint16_t *irw  = (const uint16_t *)ir_line;
            uint16_t *dw = (uint16_t *)dst;
            uint32_t di = 0, iri = 0;
            if (ch == 3) {
                for (uint32_t k = 1; k <= samples; k++) {
                    dw[di++] = rgbw[k - 1];
                    if (k % 3u == 0) {
                        dw[di++] = irw[iri];
                        iri += 3u;
                    }
                }
            } else {
                for (uint32_t k = 0; k < samples; k++) {
                    dw[di++] = rgbw[k];
                    dw[di++] = irw[k];
                }
            }
        } else {
            uint32_t di = 0, iri = 0;
            if (ch == 3) {
                for (uint32_t k = 1; k <= samples; k++) {
                    dst[di++] = rgb_line[k - 1];
                    if (k % 3u == 0) {
                        dst[di++] = ir_line[iri];
                        iri += 3u;
                    }
                }
            } else {
                for (uint32_t k = 0; k < samples; k++) {
                    dst[di++] = rgb_line[k];
                    dst[di++] = ir_line[k];
                }
            }
        }
    }
    if (prev_rgb)
        memcpy(prev_rgb, in2 + (size_t)(nl - 1u) * 2u * slb + slb, slb);
}

/* CBaseMethod2890::CorrectIRShd [0x11c304..0x11c54c]:
 * Per pixel (4 x u16): dark-subtracts ch 0..3 (clamping >= 0), removes R leakage
 * from IR via clamp((IR - k*R) * (60928 - shd_ir) / 16384, 0, 65535), and scales
 * R,G,B by white shading / 16384.0 when white shading is loaded. */
void avl_correct_ir_shd(dse5400 *s, uint16_t *rgbi, uint32_t pixels, uint32_t start, uint32_t sub,
                        int use_diffuser, int use_dblclk, int use_nonstd_dark)
{
    if (!s || !rgbi || !pixels || !s->have_shading) return;
    if (!sub) sub = 1;
    const uint16_t (*dtab)[SHD_W] = use_nonstd_dark ? s->dark_nonstd
                                  : use_diffuser    ? s->dark_diffuser
                                  : use_dblclk      ? s->dark_dblclk
                                                    : s->dark;
    const uint16_t (*wtab)[SHD_W] = use_diffuser    ? s->white_diffuser
                                  : use_dblclk      ? s->white_dblclk
                                                    : s->white;
    const double k = s->ir_crosstalk_k;
    for (uint32_t x = 0; x < pixels; x++) {
        uint32_t d[4] = { 0, 0, 0, 0 }, w[4] = { 0, 0, 0, 0 };
        uint32_t idx = start + x * sub;
        if (idx + sub > SHD_W) idx = SHD_W > sub ? SHD_W - sub : 0;
        for (uint32_t j = 0; j < sub; j++)
            for (int c = 0; c < 4; c++) {
                d[c] += dtab[c][idx + j];
                w[c] += wtab[c][idx + j];
            }
        uint16_t *p = rgbi + (size_t)x * 4u;
        for (int c = 0; c < 4; c++) {
            uint16_t dk = (uint16_t)(d[c] / sub);
            p[c] = p[c] > dk ? (uint16_t)(p[c] - dk) : 0;
        }
        double ir_scale = ((double)(w[3] / sub)) / 16384.0;
        if (ir_scale <= 0.0) ir_scale = 1.0;
        double ir_v = ((double)p[3] - k * (double)p[0]) * ir_scale;
        if (ir_v < 0.0) ir_v = 0.0;
        if (ir_v > 65535.0) ir_v = 65535.0;
        p[3] = (uint16_t)ir_v;
        for (int c = 0; c < 3; c++) {
            double sc = ((double)(w[c] / sub)) / 16384.0;
            if (sc > 0.0) {
                double v = (double)p[c] * sc;
                if (v > 65535.0) v = 65535.0;
                p[c] = (uint16_t)v;
            }
        }
    }
}

/* -------------------------------------------------------------- calibration */

/* SETTempScanParameter / SETDoubleClockScanParameter [0x131bd4 / 0x131d44] */
void avl_temp_scan_parameter(dse5400 *s, sp_t *p, int diffuser, int dblclk)
{
    memset(p, 0, sizeof *p);
    if (dblclk) {
        p->xres = p->yres = 0x0a8c; /* 2700 dpi */
        p->pixels = 0x0a38;         /* 2616 px */
        p->index_not_last = 1;
    } else {
        p->xres = p->yres = s->ab.optical ? s->ab.optical : DSE5400_OPTICAL_DPI; /* 5400 dpi */
        p->pixels = DSE5400_MAX_PIXELS; /* 5232 px (0x1470) */
        p->index_not_last = 0;
    }
    p->lines = 1;
    p->ulx = p->uly = 0;
    p->length = (uint16_t)((p->xres + p->lines * 300u - 1) / p->xres);
    p->width  = (uint16_t)((p->yres + p->pixels * 300u - 1) / p->yres);
    if (!p->length) p->length = 1;
    p->mode = 4;
    p->b0d = 0;
    p->bits = (s->cal_mode == 3 || s->cal_mode == 2) ? 0x30 : 0x18;
    p->b0f = 5;
    p->highlight = 0xff;
    p->shadow = 0;
    p->flags = 0x9008 | ((s->cal_mode == 2 || s->cal_mode == 3) ? SPF_IR : 0);
    p->focus = 0;
    p->exp_r = p->exp_g = p->exp_b = 100;
    p->exp_ir = 100;
    if (diffuser && !dblclk) {
        p->diffuser_on = 1;
        p->diffuser_bits = 0x04; /* d[62] = 0x05 in DoSetupV4 diffuser pass */
    }
}

/* ReadCaliData / ReadDarkCaliData [0x1326f0..0x132860]:
 * When cal_mode == 2 || 3, reads 2 * lines * ppl * bpc bytes and runs
 * DoExtractRGBData to produce 4-channel [R, G, B, IR] calibration samples. */
static uint8_t *read_cali_data(dse5400 *s, uint8_t fmt[CAL_FMT_LEN], uint32_t *count, uint8_t dtc)
{
    uint32_t ppl_base = be16(fmt);
    uint32_t lines_in = fmt[3];
    uint32_t bpc = fmt[2];
    uint32_t size = lines_in * ppl_base * bpc;
    int is_color_cal = (s->image_mode == 4 || (fmt[5] & 8));
    uint32_t ppl = is_color_cal ? ppl_base * 3u : ppl_base;
    fmt[3] = (uint8_t)(fmt[3] / 3);
    int is4 = (s->cal_mode == 2 || s->cal_mode == 3);
    *count = is4 ? (is_color_cal ? ppl_base * 4u : ppl_base * 2u) : ppl;

    if (!is4) {
        uint8_t *p = malloc(size ? size : 1);
        if (!p) { s->last_error = AVE_NOMEM; return NULL; }
        if (!av_read(s, dtc, size, p)) { free(p); return NULL; }
        return p;
    }

    uint32_t wire_size = size * 2u;
    uint8_t *wire = malloc(wire_size ? wire_size : 1);
    uint32_t out_size = is_color_cal ? (size / 3u) * 4u : size * 2u;
    uint8_t *out = malloc(out_size ? out_size : 1);
    if (!wire || !out) {
        free(wire); free(out);
        s->last_error = AVE_NOMEM;
        return NULL;
    }
    if (!av_read(s, dtc, wire_size, wire)) {
        free(wire); free(out);
        return NULL;
    }
    /* Convert LE16 -> host order before DoExtractRGBData, then back to LE16
     * for cal_average (which expects LE16 input). */
    int saved_is16 = s->is16;
    int saved_dc = s->double_clock;
    s->is16 = (bpc == 2);
    s->double_clock = 0;
    if (s->is16) {
        uint16_t *w = (uint16_t *)wire;
        for (uint32_t i = 0; i < wire_size / 2u; i++) w[i] = le16(wire + i * 2u);
    }
    unsigned ch = is_color_cal ? 3u : 1u;
    uint16_t slb = (uint16_t)(ppl * bpc);
    uint32_t nl = slb ? (size / slb) : 0;
    do_extract_rgb_data(s, wire, out, nl, slb, ch, NULL);
    if (s->is16) {
        for (uint32_t i = 0; i < out_size / 2u; i++) {
            uint16_t v = ((uint16_t *)out)[i];
            put_le16(out + i * 2u, v);
        }
    }
    s->is16 = saved_is16;
    s->double_clock = saved_dc;
    free(wire);
    return out;
}

static void shift_into_bank(uint16_t dst[SHD_CH][SHD_W], const uint16_t *src, uint32_t count, unsigned ch)
{
    memset(dst, 0, SHD_BANK_BYTES);
    uint32_t n = count / ch;
    if (n > SHD_W) n = SHD_W;
    if (!n) return;
    for (uint32_t i = 0; i < n; i++) {
        uint32_t si = (i == n - 1) ? n - 1 : i + 1;
        for (unsigned c = 0; c < ch && c < SHD_CH; c++)
            dst[c][i] = src[(size_t)si * ch + c];
    }
}

/* DoFSV1Calibration: program the calibration window. */
static int do_fsv1_calibration(dse5400 *s, int16_t focus, int diffuser, int dblclk)
{
    sp_t p;
    s->ab.optical = DSE5400_OPTICAL_DPI;
    avl_temp_scan_parameter(s, &p, diffuser, dblclk);
    p.focus = focus;
    if (!av_test_unit_ready(s)) return 0;
    if (!avl_set_scan_parameter(s, &p)) return 0;
    return av_test_unit_ready(s);
}

/* DoSetupV4 [0x131720..0x131a48]:
 * Nested 2 x 3 multi-pass calibration matrix:
 *   pass 0 (dark_phase=1, READ 0x66): i=0 dblclk, i=1 diffuser, i=2 normal
 *   pass 1 (dark_phase=0, READ 0x62): i=0 dblclk, i=1 diffuser, i=2 normal
 * Saves all six 0xa8c0-byte shading cache files. */
int avl_do_setup_v4(dse5400 *s, dse5400_progress_fn cb, void *ud)
{
    static const struct { int diffuser; int dblclk; const char *dname; const char *wname; } modes[3] = {
        { 0, 1, "darkAvgofDoubleClock.bin", "whiteAvgofDoubleClock.bin" },
        { 1, 0, "darkAvgofDiffuser.bin",    "whiteAvgofDiffuser.bin"    },
        { 0, 0, "darkAvgofNormal.bin",      "whiteAvgofNormal.bin"      },
    };
    uint16_t *tmp_dark[3] = { NULL, NULL, NULL };
    uint32_t tmp_count[3] = { 0, 0, 0 };
    int ok = 1;
    const unsigned ch = (s->cal_mode == 2 || s->cal_mode == 3) ? 4u : 3u;
    const int n_passes = s->dark_only ? 1 : 2;

    s->calibrating = 1;
    s->init_calibration = 1;

    for (int pass = 0; pass < n_passes && ok; pass++) {
        s->dark_phase = (pass == 0);
        for (int i = 0; i < 3 && ok; i++) {
            if (dse5400i_should_cancel(s)) { s->last_error = AVE_CANCELLED; ok = 0; break; }
            if (cb) {
                char msg[64];
                snprintf(msg, sizeof msg, "calibrating %s (%d/3)",
                         pass == 0 ? "dark" : "white", i + 1);
                cb(ud, msg, (pass * 3 + i) / (double)(n_passes * 3));
            }
            s->first_line_pending = 1;
            if (!do_fsv1_calibration(s, 0, modes[i].diffuser, modes[i].dblclk)) { ok = 0; break; }
            if (pass == 1 && i == 2) s->calibrating = 0; /* matches MFSBaseLib 0x1318ec */

            uint8_t fmt[CAL_FMT_LEN];
            if (!avl_get_calibration_format(s, fmt) || !av_is_ready(s, 0x168)) { ok = 0; break; }
            uint32_t count = 0;
            uint8_t dtc = (pass == 0) ? DT_CALIB_DARK
                        : ((s->image_mode == 4 || (be32(fmt + 4) & 0x80000)) ? DT_CALIB_COLOR : DT_CALIB_GRAY);
            uint8_t *raw = read_cali_data(s, fmt, &count, dtc);
            if (!raw) { ok = 0; break; }
            uint16_t *avg = cal_average(fmt, count, raw);
            free(raw);
            if (!avg) { s->last_error = AVE_NOMEM; ok = 0; break; }
            fmt[3] = (uint8_t)(fmt[3] * 3);
            s->cal_count = count;

            if (pass == 0) {
                tmp_dark[i] = avg;
                tmp_count[i] = count;
            } else {
                uint16_t *dark = tmp_dark[i];
                uint32_t dcnt = tmp_count[i] < count ? tmp_count[i] : count;
                if (dark) {
                    for (uint32_t k = 0; k < dcnt; k++)
                        avg[k] = (uint16_t)(avg[k] - dark[k]);
                } else {
                    dark = calloc(count ? count : 1, sizeof *dark);
                    tmp_dark[i] = dark;
                }
                if (!dark) { free(avg); s->last_error = AVE_NOMEM; ok = 0; break; }
                uint32_t ability = be32(fmt + 4);
                if (ability & 0x40000) cal_dark_shading(s, fmt, count, dark);
                cal_dark_smooth(dark, count, ch);
                cal_white_shading(s, fmt, count, avg);

                uint16_t (*dbank)[SHD_W] = (i == 0) ? s->dark_dblclk : (i == 1) ? s->dark_diffuser : s->dark;
                uint16_t (*wbank)[SHD_W] = (i == 0) ? s->white_dblclk : (i == 1) ? s->white_diffuser : s->white;
                shift_into_bank(dbank, dark, count, ch);
                shift_into_bank(wbank, avg, count, ch);
                if (i == 2) {
                    shift_into_bank(s->dark_raw, dark, count, ch);
                    shift_into_bank(s->white_raw, avg, count, ch);
                }
                save_raw(s, modes[i].dname, dbank, SHD_BANK_BYTES);
                save_raw(s, modes[i].wname, wbank, SHD_BANK_BYTES);
                free(avg);
            }
        }
    }

    for (int i = 0; i < 3; i++) free(tmp_dark[i]);
    s->calibrating = 0;
    s->init_calibration = 0;
    s->dark_phase = 0;
    if (ok && !s->dark_only) {
        s->load_cache = 0;
        s->have_shading = 1;
    }
    dse5400_logf(s, 1, "DoSetupV4 calibration %s", ok ? "done" : "failed");
    return ok;
}

/* DoCalibration -> DoSetupV4 on FS-V4 */
int avl_do_calibration(dse5400 *s)
{
    return avl_do_setup_v4(s, NULL, NULL);
}

/* DoInitializeScanner */
static int do_initialize_scanner(dse5400 *s, dse5400_progress_fn cb, void *ud)
{
    if (!avl_reset_to_initial_state(s, 0)) return 0;
    if (!av_test_unit_ready(s)) return 0;
    if (!warm_up_check(s, cb, ud)) return 0;
    if (!avl_reset_to_initial_state(s, 0)) return 0;
    if (!av_test_unit_ready(s)) return 0;
    av_delay_ticks(0x3d);
    if (cb) cb(ud, "calibrating", -1);
    if (!avl_do_setup_v4(s, cb, ud)) return 0;
    s->state = 2;
    return 1;
}

/* InitializeScanner */
int avl_initialize_scanner(dse5400 *s)
{
    int ok = av_test_unit_ready(s);
    if (ok) {
        if (!s->first_init) {
            uint8_t st;
            s->state = (avl_check_scanner_state(s, 2, &st) && st == 0) ? 1 : 2;
        }
        if (s->state == 1 || s->state == 0) {
            s->ability_valid = 0;
            ok = do_initialize_scanner(s, NULL, NULL);
        }
    }
    return ok;
}

int avl_initialize_scanner_cb(dse5400 *s, dse5400_progress_fn cb, void *ud)
{
    int ok = av_test_unit_ready(s);
    if (ok && (s->state == 1 || s->state == 0)) {
        s->ability_valid = 0;
        ok = do_initialize_scanner(s, cb, ud);
    }
    return ok;
}

/* DarkCalibrationV4 [0x132960..0x132999]:
 * Issues SEND 0x91 (8 B) {gain_r, gain_g, gain_b, 0,0,0,0,0} then reads dark
 * shading into Bank 8 (s->dark_nonstd). */
int avl_dark_calibration(dse5400 *s, const double exp[3], uint8_t diffuser_type)
{
    if (!av_is_ready(s, 0x168)) return 0;
    uint8_t gcfg[8] = { s->gain_code[0], s->gain_code[1], s->gain_code[2], 0, 0, 0, 0, 0 };
    if (!av_send(s, DT_DARK_CFG, 0, sizeof gcfg, gcfg)) return 0;

    sp_t p;
    s->ab.optical = DSE5400_OPTICAL_DPI;
    avl_temp_scan_parameter(s, &p, diffuser_type != 0, 0);
    if (diffuser_type >= 1 && diffuser_type <= 6) {
        p.diffuser_on = 1;
        p.diffuser_bits = (uint8_t)(1u << (diffuser_type + 1));
    }
    p.exp_r = (uint16_t)(int)(100.0 * exp[0]);
    p.exp_g = (uint16_t)(int)(100.0 * exp[1]);
    p.exp_b = (uint16_t)(int)(100.0 * exp[2]);
    if (!av_test_unit_ready(s)) return 0;
    s->calibrating = 1;
    s->init_calibration = 0;
    int set_ok = avl_set_scan_parameter(s, &p);
    s->calibrating = 0;
    if (!set_ok) return 0;

    uint8_t fmt[CAL_FMT_LEN];
    if (!avl_get_calibration_format(s, fmt)) return 0;
    if (!av_test_unit_ready(s)) return 0;
    uint32_t count = 0;
    uint8_t *raw = read_cali_data(s, fmt, &count, DT_CALIB_DARK);
    if (!raw) return 0;
    uint16_t *dark = cal_average(fmt, count, raw);
    free(raw);
    if (!dark) { s->last_error = AVE_NOMEM; return 0; }
    fmt[3] = (uint8_t)(fmt[3] * 3);
    s->cal_count = count;

    const unsigned ch = (s->cal_mode == 2 || s->cal_mode == 3) ? 4u : 3u;
    cal_dark_shading(s, fmt, count, dark);
    cal_dark_smooth(dark, count, ch);
    shift_into_bank(s->dark_nonstd, dark, count, ch);
    free(dark);
    return 1;
}

/* ------------------------------------------------ mechanics, focus, button */

int avl_paper_feed(dse5400 *s)
{
    if (!av_is_ready(s, 0x168)) return 0;
    return av_object_position(s, 2);
}

/* ReadHolderInfo: READ 0x87 (8 bytes) followed by a readiness check */
int avl_read_holder(dse5400 *s, uint8_t info[8])
{
    memset(info, 0, 8);
    if (!av_read(s, DT_HOLDER, 8, info)) return 0;
    return av_is_ready(s, 0x168);
}

/* SendHolderControl: frame 1..N moves to that frame, 0xff ejects. */
int avl_send_holder_control(dse5400 *s, uint8_t frame)
{
    if (s->first_init && !av_is_ready(s, 0x168)) return 0;
    uint8_t info[8];
    if (!avl_read_holder(s, info)) return 0;
    if (info[2] < frame && frame != 0xff) {
        s->last_error = s->first_init ? 0xcc : AVE_PARAM;
        return 0;
    }
    uint8_t b[8] = { info[0], frame };
    return av_send(s, DT_HOLDER, 0, 8, b);
}

/* SetOpticalControl [0x127d3c..0x127e68]:
 * Clamps position to [-190, +190] (±0xbe) and adds force bypass flag. */
int avl_set_optical_control(dse5400 *s, int16_t pos, int force)
{
    if (pos > DSE5400_FOCUS_HW_LIMIT) pos = DSE5400_FOCUS_HW_LIMIT;
    if (pos < -DSE5400_FOCUS_HW_LIMIT) pos = -DSE5400_FOCUS_HW_LIMIT;
    if (!av_is_ready(s, 600)) return 0;
    if (!force && pos == s->last_focus) return 1;
    uint8_t b[8] = { 0 };
    uint16_t w = pos < 1 ? (uint16_t)(-pos) : (uint16_t)(pos | 0x8000);
    put_be16(b, w);
    int ok = av_send(s, DT_FOCUS, 0, 8, b);
    s->last_focus = pos;
    return ok;
}

/* ReadPushButton [0x129df4..0x129f30]:
 * READ 0xA1 (8 B); if buf[0] & 1, clear latch via SEND 0xA1 {1,0,0,0,0,0,0,0};
 * reports *pressed = 1 when buf[0] == 1. */
int avl_read_button(dse5400 *s, int *pressed)
{
    if (pressed) *pressed = 0;
    if (s->scanning || s->busy) return 1;
    if (!av_is_ready(s, 0x168)) return 0;
    uint8_t b[8] = { 0 };
    if (!av_read(s, DT_BUTTON, sizeof b, b)) return 0;
    if (b[0] & 0x01) {
        if (b[0] == 1 && pressed) *pressed = 1;
        uint8_t clr[8] = { 1, 0, 0, 0, 0, 0, 0, 0 };
        if (!av_send(s, DT_BUTTON, 0, sizeof clr, clr)) return 0;
    }
    return 1;
}

/* Convert16BitGammaTable + SetGammaTable */
int avl_set_gamma_table(dse5400 *s, const uint8_t *t, uint8_t channel, uint32_t size)
{
    uint8_t out[0x200];
    uint32_t per = size >> 8;
    for (uint32_t i = 0; i < 256; i++) {
        uint32_t sum = 0;
        for (uint32_t k = 0; k < per; k++) sum += t[k + i * per];
        uint16_t v;
        if (i == 0) v = (uint16_t)(t[0] << 8);
        else if (i == 1) v = (uint16_t)((sum + t[per] * 0x100u) >> 1);
        else if (i == 0xfe) v = (uint16_t)((sum + t[per * 0xfe] * 0x100u) >> 1);
        else if (i == 0xff) v = (uint16_t)(t[per * 0xff + 0xff] << 8);
        else v = (uint16_t)sum;
        put_le16(out + 2 * i, v);
    }
    uint16_t q = (channel == 0 || channel > 3) ? 2 : channel;
    return av_send(s, DT_GAMMA, (uint16_t)(q - 1), sizeof out, out);
}

/* ---------------------------------------------------- scan parameters */

static int chk_scan_main_parm(dse5400 *s, sp_t *p)
{
    if (!(p->flags & SPF_PIXELMODE)) {
        if (!p->width || !p->length) return 0;
        p->xres = (uint16_t)((p->width + (uint32_t)p->pixels * s->base_unit - 1) / p->width);
        p->yres = (uint16_t)((p->length + (uint32_t)p->lines * s->base_unit - 1) / p->length);
    }
    if (!p->yres || !p->xres) return 0;
    if (!p->exp_r) p->exp_r = 100;
    if (!p->exp_g) p->exp_g = 100;
    if (!p->exp_b) p->exp_b = 100;
    return 1;
}

static int send_asic_shading_data(dse5400 *s, const sp_t *p);
static int set_scan_parameter_ex(dse5400 *s, sp_t *p);

/* SetScanParameterV4 [0x134040..0x134efc] */
int avl_set_scan_parameter(dse5400 *s, const sp_t *in)
{
    if (!s->ability_valid && !avl_get_scanner_ability(s)) return 0;

    sp_t p = *in;
    if (!(p.flags & SPF_EXTENDED)) {
        p.nonstd_dark = 0;
        p.diffuser_bits = 0;
        p.exp_ir = 0;
        p.diffuser_on = 0;
        p.manual_focus_keep = 0;
        p.subx_half = 0;
    }
    if (!p.xres || !p.yres) { s->last_error = AVE_PARAM; return 0; }

    /* Double-clock flag [toc+0x37ac]: xres > 1350 && !calibrating */
    s->double_clock = (p.xres > DSE5400_DOUBLE_CLOCK_DPI && !s->calibrating) ? 1 : 0;

    s->ulx5400 = (uint16_t)((uint32_t)p.ulx * 0x1518u / p.xres);
    p.uly = (uint16_t)((uint32_t)p.uly * 0x1518u / p.yres);
    s->one_line = p.multi_sample && p.focus_mode != 1 && p.film_flag == 1 && (p.flags & SPF_IR);
    if (s->one_line) { s->last_error = AVE_PARAM; return 0; }

    s->gray_from_color = p.mode == 2;
    if (s->gray_from_color) { p.mode = 4; p.bits = (uint8_t)(p.bits * 3); }
    s->base_unit = (p.flags & SPF_BASE2400) ? 0x960 : 300;
    p.ulx = s->ulx5400;
    if (!chk_scan_main_parm(s, &p)) { s->last_error = AVE_PARAM; return 0; }

    s->flag4000 = 0;
    if (!(p.flags & SPF_EXTENDED)) {
        s->caps &= ~0x200u;
    } else {
        s->flag4000 = (p.flags & SPF_4000) != 0;
        if (!s->first_init || !(p.flags & SPF_0800)) s->caps &= ~0x200u;
        else s->caps |= 0x200;
        if (p.flags & SPF_MULTI_SCAN) {
            p.lines = p.multi_lines;
            p.flags &= 0xfffe;
            s->ir_mode = 0;
            s->multi_scan = 1;
        } else {
            s->multi_scan = 0;
        }
    }
    s->yscale = 0;
    s->xscale = 0;
    if (s->ab.f64 & 8) {
        p.b0d = 0;
        /* [0x1343a4..0x134400]: skip SetOpticalControl when calibrating or manual_focus_keep */
        if (!s->calibrating && !p.manual_focus_keep) {
            if (!avl_set_optical_control(s, p.focus, (p.flags & SPF_0080) ? 1 : 0))
                return 0;
        }
        s->focus_flag = (p.flags & SPF_FOCUS) != 0;
    }
    s->req_lines = p.lines;
    uint16_t req_pixels = p.pixels;

    if (s->scanner_type != 5 && !s->speed_mode) {
        s->last_error = AVE_PARAM;
        return 0;
    }
    if (p.mode > 1) {
        uint32_t r;
        if (!s->flag4000)
            r = p.yres ? p.yres : (p.length + (uint32_t)p.lines * s->base_unit - 1) / p.length;
        else
            r = (p.length + (uint32_t)p.lines * s->base_unit - 1) / p.length;
        r &= 0xffff;
        /* Exact DS116E MFSBaseLib [0x1344f4..0x1346fc] resolution snapping */
        s->yscale = 1;
        if (p.final_scan == 1) {
            if (r == 5400) s->yscale = 0;
        } else {
            if (r == 168 || r == 337 || r == 675 || r == 1350 || r == 2700 || r == 5400)
                s->yscale = 0;
        }
        if (p.final_scan == 1) {
            if (p.flags & SPF_IR) {
                r = (r > 1350) ? 5400 : 2700;
            } else {
                if (r > 1350) r = 5400;
                else if (r > 675) r = 2700;
                else if (r > 337) r = 1350;
                else r = 675;
            }
        } else {
            if (r > 2700) r = 5400;
            else if (r > 1350) r = 2700;
            else if (r > 675) r = 1350;
            else if (r > 337) r = 675;
            else if (r > 168) r = 337;
            else r = 168;
        }
        if (p.index_last) { r = 337; s->yscale = 1; }
        if (p.index_not_last && r == 5400) { r = 2700; s->yscale = 0; }
        s->xsub = (uint16_t)(5400u / r);
        if (p.subx_half) s->xsub = (uint16_t)(s->xsub / 2u);
        if (!p.index_last) {
            if (s->yscale && !p.index_not_last)
                p.lines = (uint16_t)(int)(0.5 + ((double)p.length * (double)r) / (double)p.yres);
        } else {
            p.lines = 0x1e7; /* 487 */
        }
        p.yres = (uint16_t)r;
    }
    if (s->probe_yres && p.mode > 1 && p.yres == s->ab.optical) {
        p.lines = (uint16_t)((uint32_t)p.lines * s->probe_yres / p.yres);
        s->req_lines = p.lines;
        p.yres = s->probe_yres;
        s->yscale = 0;
        s->xsub = 1;
    }
    if (s->b200) s->b202 = (uint16_t)(p.yres / (s->optical_res / s->b200));
    s->scan_lines = p.lines;

    uint32_t align;
    if (p.mode == 4) align = s->ab.align_color;
    else if (p.mode > 3) { s->last_error = AVE_PARAM; return 0; }
    else if (p.mode < 2) align = s->ab.align_lineart;
    else align = s->ab.align_gray;
    if (!align) align = 1;

    s->line_bytes = (uint16_t)(((uint32_t)p.pixels * p.bits) >> 3);
    if (p.mode >= 2) {
        s->xscale = s->yscale;
        p.pixels = (uint16_t)(align * ((align + ((uint32_t)p.yres * p.width) / p.xres - 1) / align));
        p.xres = p.yres;
        if (s->yscale == 0 && p.pixels < in->pixels) {
            p.pixels = (uint16_t)(align * ((in->pixels + (align - 1)) / align));
            s->xscale = 4;
            p.width = (uint16_t)((p.yres + (uint32_t)p.pixels * s->base_unit - 1) / p.yres);
        }
        if (in->pixels < p.pixels) s->xscale = 1;
        if (s->probe_yres && p.yres == s->probe_yres) {
            p.xres = s->ab.optical;
            p.pixels = (uint16_t)(align * ((in->pixels + (align - 1)) / align));
            s->xscale = 0;
        }
    }
    s->req_pixels = req_pixels;
    s->scan_line_bytes = (uint16_t)(((uint32_t)p.pixels * p.bits) >> 3);
    s->scan_pixels = p.pixels;
    if (!s->scan_line_bytes) return 0;
    if (p.pixels != req_pixels) {
        p.width = p.pixels;
        p.length = s->scan_lines;
    }
    if (s->xscale == 1) {
        dse5400_logf(s, 1, "width %u is not a multiple of %u: host X scaling is not supported", req_pixels, align);
        s->last_error = AVE_PARAM;
        return 0;
    }

    const int deep = p.bits == 0x30 || p.bits == 0x10;
    const float scale = deep ? 10000.0f : 1000000.0f;
    float st;
    if (s->yscale == 2)
        st = (scale * (float)(int)(s->scan_lines + 1)) / (float)s->req_lines;
    else
        st = (scale * (float)(int)(s->req_lines + 1)) / (float)s->scan_lines;
    s->ystep = d2u((double)st);
    if (s->ystep > (uint32_t)scale) s->ystep = (uint32_t)scale;
    s->yacc = (uint32_t)scale;
    s->yden = 0;

    s->active_diffuser = p.diffuser_on;
    s->active_subx_half = p.subx_half;
    s->active_nonstd_dark = (uint8_t)(p.nonstd_dark == 1);

    int ok = set_scan_parameter_ex(s, &p);
    /* DS116E MFSBaseLib [0x134ebc..0x134ee4]: skips SendAsicShaddingData when
     * calibrating OR when SPF_IR (0x0001) is set. */
    if (ok && !s->calibrating && !(p.flags & SPF_IR))
        ok = send_asic_shading_data(s, &p);
    dse5400_logf(s, 2, "SetScanParameterV4 %s: %ux%u px @ %u/%u dpi, line %u B (out %u B), ir %d ms %d gd %d dc %d",
                 ok ? "ok" : "failed", s->scan_pixels, s->scan_lines, p.xres, p.yres,
                 s->scan_line_bytes, s->line_bytes, s->ir_mode, s->multisample,
                 p.diffuser_on, s->double_clock);
    return ok;
}

/* SetScanParameterEx (V4) [0x134f30..0x1359b4]: build and send SET WINDOW. */
static int set_scan_parameter_ex(dse5400 *s, sp_t *p)
{
    uint8_t w[0x50];
    memset(w, 0, sizeof w);
    uint8_t *d = w + 8; /* window descriptor */
    s->focus_param = (uint16_t)p->focus;

    int ext = 0;
    uint16_t er = 100, eg = 100, eb = 100;
    uint8_t eir = 100;
    if ((p->flags & SPF_EXTENDED) && (s->ab.flags & 2)) {
        ext = 1;
        if (s->ab.f64 & 8) {
            if (s->ae_override[0] == 0.0) {
                er = p->exp_r; eg = p->exp_g; eb = p->exp_b;
                eir = p->exp_ir ? p->exp_ir : 100;
            } else {
                er = (uint16_t)(int)(100.0 * s->ae_override[0]);
                eg = (uint16_t)(int)(100.0 * s->ae_override[1]);
                eb = (uint16_t)(int)(100.0 * s->ae_override[2]);
                eir = (uint8_t)(int)(100.0 * s->ae_override[0]);
                s->ae_override[0] = s->ae_override[1] = s->ae_override[2] = 0.0;
            }
        } else {
            er = eg = eb = 0; eir = 0;
        }
    }
    uint32_t xfer = ext ? 0x46 : 0x3b;
    put_be16(w + 6, ext ? 0x3e : 0x33);
    s->multisample = (p->flags & SPF_MULTISAMPLE) != 0;
    if (s->multisample) xfer++;
    xfer += 2; /* V4 ALWAYS adds 2 [0x1357ac / 0x1357b4]: 0x48 ext, 0x49 ext+MS */

    put_be16(d + 2, p->xres);
    put_be16(d + 4, p->yres);
    put_be32(d + 6, p->ulx);
    put_be32(d + 10, p->uly);
    put_be32(d + 14, p->width);
    put_be32(d + 18, p->length);
    uint16_t v = (uint16_t)(p->brightness + 0x80);
    if (v > 0xff) v = 0xff;
    d[22] = (uint8_t)v;
    d[23] = 0x80;
    v = (uint16_t)(p->contrast + 0x80);
    if (v > 0xff) v = 0xff;
    d[24] = (uint8_t)v;
    switch (p->mode) {
    case 0: d[25] = 0; break;
    case 1: d[25] = 1; break;
    case 2: case 3: d[25] = 2; break;
    case 4: d[25] = 5; break;
    default: s->last_error = 0x75; return 0;
    }
    /* Audit Fix #1 [0x1352c4..0x1352f0]: 12-bit (0x0c) for 48-bit RGB & 16-bit gray */
    s->is16 = 1;
    uint8_t bpc = p->bits;
    if (bpc == 0x18) { bpc = 8; s->is16 = 0; }
    else if (bpc == 0x30 || bpc == 0x10) bpc = 0x0c;
    d[26] = bpc;
    s->lineart = 0;
    uint16_t ht = v;
    if (d[25] == 0) { ht = 0; s->lineart = 1; }
    else if (d[25] == 1) {
        ht = p->halftone;
        if (s->ab.f6a < p->halftone || p->halftone == 0) ht = (uint16_t)(s->ab.f6a + 1);
        s->lineart = 1;
    }
    put_be16(d + 27, (uint16_t)(ht - 1));
    d[29] = p->invert ? 0x83 : 0x03;
    d[40] = 0xff;
    d[41] = ext ? 0x14 : 9;
    uint8_t bs1 = 0x40;
    s->mirror = 0;
    if (p->b0d == 1) {
        bs1 = 0xc0;
        if (s->caps & ~8u) s->mirror = 1;
    }
    s->image_mode = p->mode;
    s->b0d = p->b0d;
    if (p->mode == 4) bs1 |= 0x20;
    else if (p->mode == 2) {
        switch (p->gray_filter) {
        case 0: bs1 |= 0x30; break;
        case 1: bs1 |= 0x08; break;
        case 2: bs1 |= 0x10; break;
        case 3: bs1 |= 0x18; break;
        default: break;
        }
    }
    d[42] = bs1;
    d[43] = p->highlight;
    d[44] = p->shadow;
    put_be16(d + 45, (uint16_t)(((uint32_t)p->pixels * p->bits) >> 3));
    put_be16(d + 47, p->lines);
    uint8_t bs2 = p->b0d == 2 ? 0x80 : 0;
    if (p->flags & SPF_0010) bs2 |= 4;
    if (p->flags & SPF_0100) bs2 |= 2;
    uint8_t bs3 = 0;
    if (p->flags & SPF_0004) bs3 |= 8;
    if (p->flags & SPF_MULTI_SCAN) { s->caps |= 0x1000; bs3 |= 4; d[58] = p->multi_scan; }
    else s->caps &= ~0x1000u;
    if (p->flags & SPF_MULTISAMPLE) { bs3 |= 2; d[61] = p->multi_sample; }
    if (p->flags & SPF_0080) bs3 |= 0x80;
    if (p->index_not_last == 1) bs3 |= 0x40;
    if ((p->flags & SPF_IR) && (s->cal_mode == 2 || s->cal_mode == 3)) {
        s->ir_mode = 1;
        bs3 |= 0x01;
    } else {
        s->ir_mode = 0;
        bs3 |= 0x10; /* V4 [0x135548..0x135689]: bit 0x10 ONLY when !IR */
    }
    s->flag4000 = 0;
    if ((p->flags & SPF_EXTENDED) && (p->flags & SPF_4000)) { s->flag4000 = 1; bs2 |= 8; }
    d[49] = bs2;
    d[50] = eir;
    put_be16(d + 51, er);
    put_be16(d + 53, eg);
    put_be16(d + 55, eb);
    d[57] = bs3;

    /* V4 desc[62] [0x135639..0x1357d4]: Grain Dissolver + manual focus keep */
    uint8_t b62 = 0;
    if (p->diffuser_on) b62 = (uint8_t)(0x01 | (p->diffuser_bits & 0xfc));
    if (p->manual_focus_keep) b62 |= 0x02;
    d[62] = b62;

    if (!av_set_window(s, xfer, w)) return 0;

    s->image_mode = p->mode;
    s->aaa2 = p->mode == 4 ? s->scan_line_bytes / 3 : s->scan_line_bytes;
    s->raw_remaining = (uint32_t)s->scan_line_bytes * s->scan_lines;
    if (s->ir_mode && (s->cal_mode == 2 || s->cal_mode == 3)) {
        if (p->mode == 2) s->out_remaining = (uint32_t)s->line_bytes * s->req_lines * 2u;
        else if (p->mode == 4) s->out_remaining = (((uint32_t)s->line_bytes * s->req_lines) / 3u) * 4u;
        else s->out_remaining = (uint32_t)s->line_bytes * s->req_lines;
    } else {
        s->out_remaining = (uint32_t)s->line_bytes * s->req_lines;
    }
    if (p->flags & SPF_MULTI_SCAN) {
        s->raw_remaining *= p->multi_scan;
        s->out_remaining *= p->multi_scan;
    }
    if (p->flags & SPF_MULTISAMPLE) {
        s->raw_remaining *= p->multi_sample;
        s->out_remaining *= p->multi_sample;
    }
    /* V4 [0x135964..0x135990]: 2x pairing inside 3-line IR+MS wire blocks */
    if (s->ir_mode && s->multisample) {
        s->raw_remaining >>= 1;
        s->out_remaining >>= 1;
    }
    if (s->gray_from_color) s->out_remaining /= 3;
    s->ring_count = (uint16_t)((uint32_t)s->line_distance * (p->yres + 1u) / s->ab.optical + 2);
    s->y_line = 0;
    s->leftover = 0;
    s->first_line_pending = 1;
    return 1;
}

/* SendAsicShaddingData (V4) [0x135a80..0x138201]:
 * Selects dark/white bank from (nonstd_dark, diffuser_on, subx_half) and packs
 * IR + multi-sample segments verbatim:
 *   ir=0, ms=0: [ch]                    (n * 2)
 *   ir=0, ms=2: [ch, ch]                (n * 4)
 *   ir=0, ms>=4: [ch, ch, ch, ch]       (n * 8)
 *   ir=1, ms=0: [IR, R], [0, G], [0, B] (n * 4)
 *   ir=1, ms=2: [IR, ch, ch]            (n * 6)
 *   ir=1, ms>=4: [IR, ch, ch, IR, ch, ch] (n * 12) */
static int send_asic_shading_data(dse5400 *s, const sp_t *p)
{
    const uint32_t n = s->scan_pixels;
    const uint32_t sub = s->xsub ? s->xsub : 1;
    uint32_t start = s->ulx5400;
    if (start + n * sub > SHD_W) {
        dse5400_logf(s, 1, "scan area exceeds shading table (start %u + %u x %u > %u)", start, n, sub, SHD_W);
        s->last_error = AVE_PARAM;
        return 0;
    }
    const unsigned ms = p->multi_sample;
    const uint32_t words_per_px = s->ir_mode
        ? (ms == 0 ? 2u : (ms == 2 ? 3u : 6u))
        : (ms == 0 ? 1u : (ms == 2 ? 2u : 4u));
    const uint32_t bytes = n * words_per_px * 2u;

    uint16_t *ch_avg = malloc((size_t)n * 2u);
    uint16_t *ir_avg = malloc((size_t)n * 2u);
    uint8_t  *buf    = malloc((size_t)bytes);
    if (!ch_avg || !ir_avg || !buf) {
        free(ch_avg); free(ir_avg); free(buf);
        s->last_error = AVE_ALLOC;
        return 0;
    }

    int ok = 1;
    for (int pass = 0; pass < 2 && ok; pass++) {
        const uint16_t (*tab)[SHD_W];
        if (pass == 0) {
            tab = (p->nonstd_dark == 1) ? s->dark_nonstd
                : p->diffuser_on        ? s->dark_diffuser
                : p->subx_half          ? s->dark_dblclk
                                        : s->dark;
        } else {
            tab = p->diffuser_on        ? s->white_diffuser
                : p->subx_half          ? s->white_dblclk
                                        : s->white;
        }
        for (uint32_t i = 0; i < n; i++) {
            uint32_t sum = 0;
            for (uint32_t k = 0; k < sub; k++) sum += tab[3][start + i * sub + k];
            ir_avg[i] = (uint16_t)(sum / sub);
        }
        for (unsigned c = 0; c < 3 && ok; c++) {
            for (uint32_t i = 0; i < n; i++) {
                uint32_t sum = 0;
                for (uint32_t k = 0; k < sub; k++) sum += tab[c][start + i * sub + k];
                ch_avg[i] = (uint16_t)(sum / sub);
            }
            if (!s->ir_mode) {
                for (uint32_t r = 0; r < words_per_px; r++) {
                    uint8_t *dst = buf + (size_t)r * n * 2u;
                    for (uint32_t i = 0; i < n; i++) put_le16(dst + 2u * i, ch_avg[i]);
                }
            } else if (ms == 0) {
                /* 1x IR: qual 3/0 = [IR, R], qual 4/1 = [0, G], qual 5/2 = [0, B] */
                uint8_t *ir_dst = buf;
                uint8_t *c_dst  = buf + (size_t)n * 2u;
                if (c == 0) {
                    for (uint32_t i = 0; i < n; i++) put_le16(ir_dst + 2u * i, ir_avg[i]);
                } else {
                    memset(ir_dst, 0, (size_t)n * 2u);
                }
                for (uint32_t i = 0; i < n; i++) put_le16(c_dst + 2u * i, ch_avg[i]);
            } else {
                /* 2x: [IR, ch, ch]; 4x/8x: [IR, ch, ch, IR, ch, ch] */
                uint32_t reps = (ms == 2) ? 1u : 2u;
                for (uint32_t r = 0; r < reps; r++) {
                    uint8_t *seg = buf + (size_t)r * 3u * n * 2u;
                    uint8_t *ir_dst = seg;
                    uint8_t *c1_dst = seg + (size_t)n * 2u;
                    uint8_t *c2_dst = seg + (size_t)2u * n * 2u;
                    for (uint32_t i = 0; i < n; i++) {
                        put_le16(ir_dst + 2u * i, ir_avg[i]);
                        put_le16(c1_dst + 2u * i, ch_avg[i]);
                        put_le16(c2_dst + 2u * i, ch_avg[i]);
                    }
                }
            }
            ok = av_send(s, DT_SHADING, (uint16_t)(pass == 0 ? 3 + c : c), bytes, buf);
        }
    }
    free(ch_avg);
    free(ir_avg);
    free(buf);
    return ok;
}

/* ---------------------------------------------------- acceleration table */

static uint16_t ui_fill_table(dse5400 *s, float k)
{
    uint32_t e = s->acc_start;
    uint16_t n = 1;
    float v = (float)s->acc_start;
    s->acc_table[0] = (uint8_t)s->acc_start;
    for (;;) {
        if ((e & 0xffff) == s->acc_end) return n;
        float d = v - (float)s->acc_end;
        v = fmaf(-k, d, v);
        e = (uint32_t)(int)(0.5 + (double)v);
        s->acc_table[n] = (uint8_t)e;
        n++;
        if (n >= 999) return n;
    }
}

static uint32_t li_total_count(dse5400 *s, uint16_t n)
{
    uint32_t t = 0;
    for (uint16_t i = 0; i < n; i++) t += s->acc_table[i];
    return t;
}

static void fix_table(dse5400 *s, uint16_t n)
{
    uint32_t a = s->acc_a, b = s->acc_b;
    if (!a || !b) return;
    uint32_t t = li_total_count(s, n);
    uint32_t rem = (a * t) % b;
    uint32_t add = rem ? (b - rem) / a : 0;
    for (uint16_t i = 0; (int)i < (int)n - 1 && add; i++) {
        uint32_t room = 0xffu - s->acc_table[i];
        if (add < room) { s->acc_table[i] = (uint8_t)(s->acc_table[i] + add); add = 0; }
        else { s->acc_table[i] = (uint8_t)(s->acc_table[i] + room); add -= room; }
    }
}

uint16_t avl_get_acc_table(dse5400 *s, const uint8_t req[24])
{
    memset(s->acc_table, 0, sizeof s->acc_table);
    uint16_t total = be16(req), ramp = be16(req + 2);
    uint16_t steps = (uint16_t)(total - ramp);
    s->acc_a = be32(req + 4);
    s->acc_b = be32(req + 8);
    s->acc_start = be16(req + 12);
    s->acc_end = be16(req + 14);
    double hi = (double)1.0f, lo = (double)0.001f;
    while (1e-4 < (double)(float)(hi - lo)) {
        double mid = (double)((float)(hi + lo) * 0.5f);
        uint16_t cnt = ui_fill_table(s, (float)mid);
        if (cnt == (uint16_t)(steps + 1)) break;
        if ((uint16_t)(steps + 1) < cnt) lo = mid;
        else hi = mid;
    }
    for (; steps < total && steps + 1 < (int)sizeof s->acc_table; steps++)
        s->acc_table[steps + 1] = s->acc_table[steps];
    fix_table(s, total);
    for (uint16_t i = 0; i < total && i < sizeof s->acc_table; i++) s->acc_table[i]--;
    return total;
}

/* ------------------------------------------------------------ scanning */

static void free_pack_buf(dse5400 *s)
{
    free(s->pack_buf);
    s->pack_buf = NULL;
    free(s->ir_pack_buf);
    s->ir_pack_buf = NULL;
    free(s->prev_rgb);
    s->prev_rgb = NULL;
    free(s->accum);
    s->accum = NULL;
    s->pack_size = 0;
}

/* AllocatePackBuf: safe chunk cap >= 94,176 B (3 x 31,392 B for 5400 dpi MS+IR)
 * so integer division by scan_line_bytes never truncates to 0 lines! */
static int allocate_pack_buf(dse5400 *s)
{
    s->saved_line_bytes = s->line_bytes;
    s->saved_scan_line_bytes = s->scan_line_bytes;
    if (!s->scan_line_bytes) return 0;

    uint32_t cap = s->flag4000 ? 0x18000u : 0x18000u; /* 98,304 B >= 3 * 31,392 */
    if (s->ir_mode) {
        uint32_t wire_mult = s->multisample ? 3u : 2u;
        uint32_t per_line_wire = (uint32_t)s->scan_line_bytes * wire_mult;
        uint32_t lines_fit = cap / per_line_wire;
        if (lines_fit < 1) lines_fit = 1;
        uint32_t sz = lines_fit * (uint32_t)s->scan_line_bytes;
        if (s->raw_remaining < sz) {
            uint32_t rem_lines = s->raw_remaining / s->scan_line_bytes;
            sz = rem_lines ? rem_lines * (uint32_t)s->scan_line_bytes : s->scan_line_bytes;
        }
        uint32_t out_line = (s->image_mode == 2) ? (uint32_t)s->scan_line_bytes * 2u
                                                 : ((uint32_t)s->scan_line_bytes / 3u) * 4u;
        uint32_t nl_max = sz / s->scan_line_bytes;
        uint32_t pack_bytes = nl_max * out_line;
        s->pack_buf = malloc((size_t)pack_bytes + 32u);
        /* [0 .. 3*sz): raw 2x/3x wire; [3*sz .. 5*sz): 2x post-MS staging */
        s->ir_pack_buf = malloc((size_t)sz * 5u + 32u);
        s->prev_rgb = calloc((size_t)s->scan_line_bytes + 16u, 1);
        s->accum = calloc(0x10000, sizeof *s->accum);
        if (!s->pack_buf || !s->ir_pack_buf || !s->prev_rgb || !s->accum) {
            s->last_error = AVE_NOMEM;
            free_pack_buf(s);
            return 0;
        }
        s->pack_size = sz;
        s->b1d2 = nl_max;
        return 1;
    }

    uint32_t lines_fit = cap / s->scan_line_bytes;
    if (lines_fit < 1) lines_fit = 1;
    uint32_t sz = lines_fit * (uint32_t)s->scan_line_bytes;
    if (s->raw_remaining < sz) {
        uint32_t rem_lines = s->raw_remaining / s->scan_line_bytes;
        sz = rem_lines ? rem_lines * (uint32_t)s->scan_line_bytes : s->scan_line_bytes;
    }
    s->pack_buf = malloc((size_t)sz + 16u);
    s->accum = calloc(0x10000, sizeof *s->accum);
    if (!s->pack_buf || !s->accum) {
        s->last_error = AVE_NOMEM;
        free_pack_buf(s);
        return 0;
    }
    s->pack_size = sz;
    s->b1d2 = sz / s->scan_line_bytes;
    return 1;
}

/* StartScan: RESERVE, SCAN, then answer acceleration table requests. */
int avl_start_scan(dse5400 *s)
{
    s->scanning = 1;
    s->read_failed = 0;
    s->first_line_pending = 1;
    int ok = allocate_pack_buf(s);
    if (ok) {
        ok = 0;
        if (av_reserve(s)) {
            uint8_t flags = (uint8_t)((s->flag4000 ? 0x40 : 0) | (s->speed_mode ? 0x80 : 0));
            if (av_scan(s, flags)) {
                uint8_t idx = 0;
                for (;;) {
                    uint8_t req[0x18] = { 0 };
                    int r = av_read(s, DT_ACCEL_TABLE, sizeof req, req);
                    ok = r;
                    if (req[17] == 0) break;
                    uint16_t total = be16(req), ramp = be16(req + 2);
                    uint16_t lo = be16(req + 12), hi = be16(req + 14);
                    if (lo < hi || hi == 0 || total <= ramp) { ok = 0; break; }
                    if (req[16] == 0 && r) {
                        uint16_t n = avl_get_acc_table(s, req);
                        dse5400_logf(s, 2, "acceleration table %u: %u entries, %u->%u", idx, n, lo, hi);
                        av_send(s, DT_ACCEL_TABLE, idx, n, s->acc_table);
                    }
                    idx++;
                    if (idx >= req[17] || !r) break;
                }
            }
        }
    } else {
        free_pack_buf(s);
    }
    if (!ok) s->scanning = 0;
    return ok;
}

/* GetUnpackData [0x123aa0..0x123e90]: fill s->chunk_bytes bytes of 'dst'. */
static int get_unpack_data(dse5400 *s, uint8_t *dst)
{
    if (s->yscale == 2) { s->last_error = AVE_PARAM; return 0; }
    s->delivered = 0;
    uint8_t *out = dst;
    const uint32_t eff_ch = s->ir_mode ? (s->gray_from_color ? 2u : 4u)
                                       : (s->gray_from_color ? 1u : 3u);
    const uint32_t samples = eff_ch * s->req_pixels;
    const int whole = s->gray_from_color && !s->ir_mode && s->raw_remaining == s->chunk_bytes;
    uint32_t want = s->chunk_bytes;

    for (;;) {
        while (s->leftover == 0) {
            if (dse5400i_should_cancel(s)) {
                s->last_error = AVE_CANCELLED;
                memset(out, 0xff, s->chunk_bytes - s->delivered);
                return 0;
            }
            s->line_bytes = s->saved_line_bytes;
            s->scan_line_bytes = s->saved_scan_line_bytes;
            uint32_t n = s->pack_size;
            if ((s->caps & 0x200) && !s->ir_mode) {
                uint32_t m = (uint32_t)s->saved_scan_line_bytes * (s->chunk_bytes / s->saved_line_bytes);
                if (m <= s->pack_size) n = m;
            }
            if (s->raw_remaining < n) n = s->raw_remaining;
            if (n == 0) {
                n = s->raw_remaining;
                if (n == 0) return 1;
            }
            s->raw_remaining -= n;

            uint8_t *b = s->pack_buf;
            uint32_t bytes = 0;
            uint32_t out_lb = s->line_bytes;
            uint32_t out_slb = s->scan_line_bytes;

            if (s->ir_mode) {
                uint32_t wire_mult = s->multisample ? 3u : 2u;
                uint32_t wire_n = n * wire_mult;
                if (!av_read(s, DT_IMAGE, wire_n, s->ir_pack_buf)) {
                    memset(out, 0xff, s->chunk_bytes - s->delivered);
                    return 0;
                }
                if (s->is16) {
                    uint16_t *w = (uint16_t *)s->ir_pack_buf;
                    for (uint32_t i = 0; i < wire_n / 2u; i++) w[i] = le16(s->ir_pack_buf + 2u * i);
                }
                const uint8_t *in2 = s->ir_pack_buf;
                if (s->multisample) {
                    uint8_t *mid2 = s->ir_pack_buf + (size_t)s->pack_size * 3u;
                    extract_multi_scan_with_ir(s, s->ir_pack_buf, mid2, n, s->saved_scan_line_bytes);
                    in2 = mid2;
                }
                uint32_t nl = n / s->saved_scan_line_bytes;
                unsigned raw_ch = (s->image_mode == 2) ? 1u : 3u;
                do_extract_rgb_data(s, in2, b, nl, s->saved_scan_line_bytes, raw_ch, s->prev_rgb);

                out_slb = (raw_ch == 3u) ? ((uint32_t)s->saved_scan_line_bytes / 3u) * 4u
                                         : ((uint32_t)s->saved_scan_line_bytes * 2u);
                out_lb  = (raw_ch == 3u) ? ((uint32_t)s->saved_line_bytes / 3u) * 4u
                                         : ((uint32_t)s->saved_line_bytes * 2u);
                bytes = nl * out_slb;

                /* gray_from_color + IR [0x123c44..0x123d00]: extract G (+IR) */
                if (s->gray_from_color && raw_ch == 3u) {
                    uint32_t g_lb = (uint32_t)s->saved_line_bytes / 3u;
                    uint32_t g_slb = (uint32_t)s->saved_scan_line_bytes / 3u;
                    if (s->is16) {
                        uint16_t *w = (uint16_t *)b;
                        uint32_t npx = bytes / 8u;
                        for (uint32_t i = 0; i < npx; i++) {
                            w[i * 2u]     = w[i * 4u + 1u]; /* G */
                            w[i * 2u + 1] = w[i * 4u + 3u]; /* IR */
                        }
                    } else {
                        uint32_t npx = bytes / 4u;
                        for (uint32_t i = 0; i < npx; i++) {
                            b[i * 2u]     = b[i * 4u + 1u];
                            b[i * 2u + 1] = b[i * 4u + 3u];
                        }
                    }
                    out_lb = g_lb * 2u;
                    out_slb = g_slb * 2u;
                    bytes = nl * out_slb;
                }
                /* drop alignment padding per line */
                if (out_slb != out_lb) {
                    uint8_t *src = b, *d2 = b;
                    for (uint32_t y = 0; y < nl; y++) {
                        memmove(d2, src, out_lb);
                        d2 += out_lb;
                        src += out_slb;
                    }
                    bytes = nl * out_lb;
                }
            } else {
                if (!av_read(s, DT_IMAGE, n, b)) {
                    memset(out, 0xff, s->chunk_bytes - s->delivered);
                    return 0;
                }
                if (s->is16) {
                    uint16_t *w = (uint16_t *)b;
                    for (uint32_t i = 0; i < n / 2u; i++) w[i] = le16(b + 2u * i);
                }
                if (s->is16) {
                    uint16_t *w = (uint16_t *)b;
                    if (s->gray_from_color) {
                        for (uint32_t i = 0; i < n / 6u; i++)
                            w[i] = s->cal_mode == 3 ? w[i * 3u + 1u] : (uint16_t)(w[i * 3u + 1u] << 4);
                        n /= 3u;
                        out_slb /= 3u;
                        out_lb /= 3u;
                    } else if (s->cal_mode != 3) {
                        for (uint32_t i = 0; i < n / 2u; i++) w[i] = (uint16_t)(w[i] << 4);
                    }
                } else if (s->gray_from_color) {
                    for (uint32_t i = 0; i < n / 3u; i++) b[i] = b[i * 3u + 1u];
                    n /= 3u;
                    out_slb /= 3u;
                    out_lb /= 3u;
                }
                uint32_t nl = 0, total = n;
                uint8_t *src = b, *d2 = b;
                uint32_t step = whole ? n : out_slb;
                while (step && step <= n) {
                    if (s->xscale == 0 || s->xscale == 4) memmove(d2, src, out_lb);
                    d2 += out_lb;
                    src += step;
                    nl++;
                    n -= step;
                }
                bytes = whole ? total : out_lb * nl;
            }

            /* vertical resampling (area averaging), yscale == 1 */
            if (s->yscale == 1 && out_lb) {
                uint8_t *o = b, *in = b;
                uint32_t emitted = 0;
                const uint32_t one = s->is16 ? 10000u : 1000000u;
                for (uint32_t left = bytes; left >= out_lb; left -= out_lb) {
                    if (s->yacc < one) {
                        for (uint32_t k = 0; k < samples; k++)
                            s->accum[k] += (s->is16 ? ((uint16_t *)in)[k] : in[k]) * one;
                        s->yden += one;
                    } else {
                        s->yacc -= one;
                        s->yden += one - s->yacc;
                        for (uint32_t k = 0; k < samples; k++) {
                            uint32_t v = s->is16 ? ((uint16_t *)in)[k] : in[k];
                            uint32_t r = (uint32_t)(((uint64_t)s->accum[k] + (uint64_t)(one - s->yacc) * v) / s->yden);
                            if (s->is16) ((uint16_t *)o)[k] = (uint16_t)r;
                            else o[k] = (uint8_t)r;
                            s->accum[k] = s->yacc * v;
                        }
                        s->yden = s->yacc;
                        o += out_lb;
                        emitted++;
                    }
                    in += out_lb;
                    s->yacc += s->ystep;
                    s->y_line++;
                }
                bytes = out_lb * emitted;
            }
            s->leftover = bytes;
            s->leftover_ptr = b;
        }
        if (s->leftover < want) {
            memcpy(out, s->leftover_ptr, s->leftover);
            out += s->leftover;
            want -= s->leftover;
            s->delivered += s->leftover;
            s->leftover = 0;
            continue;
        }
        memcpy(out, s->leftover_ptr, want);
        s->leftover -= want;
        s->leftover_ptr += want;
        s->delivered += want;
        return 1;
    }
}

/* ReadScan: deliver up to 'len' bytes (checks cancel hook — Audit Fix #11). */
int avl_read_scan(dse5400 *s, void *dst, uint32_t len)
{
    if (!s->scanning) { s->last_error = AVE_NOT_SCANNING; s->busy = 0; return 0; }
    if (dse5400i_should_cancel(s)) { s->last_error = AVE_CANCELLED; s->busy = 0; return 0; }
    s->busy = 1;
    if (s->out_remaining == 0) { s->last_error = AVE_PARAM; s->busy = 0; return 1; }
    if (s->leftover == 0) {
        s->line_bytes = s->saved_line_bytes;
        s->scan_line_bytes = s->saved_scan_line_bytes;
    }
    uint32_t out_unit = s->line_bytes;
    if (s->ir_mode) {
        out_unit = s->gray_from_color ? ((uint32_t)s->line_bytes / 3u) * 2u
                                      : ((uint32_t)s->line_bytes / 3u) * 4u;
    } else if (s->gray_from_color) {
        out_unit = (uint32_t)s->line_bytes / 3u;
    }
    if (!s->gray_from_color && out_unit && len % out_unit != 0) {
        s->last_error = AVE_PARAM;
        s->busy = 0;
        return 0;
    }
    uint32_t n = len < s->out_remaining ? len : s->out_remaining;
    s->chunk_bytes = out_unit ? (n / out_unit) * out_unit : n;
    if (s->chunk_bytes == 0) s->chunk_bytes = n;

    int ok = 0;
    uint32_t saved = s->raw_remaining;
    if (!s->read_failed) {
        ok = get_unpack_data(s, dst);
        if (ok) {
            n = s->delivered;
            if (s->caps & 0x1000) s->raw_remaining = saved;
            else s->out_remaining = s->out_remaining > n ? s->out_remaining - n : 0;
        }
    }
    if (!ok) {
        if (s->last_error == AVE_CANCELLED) { s->busy = 0; return 0; }
        s->read_failed = 1;
        memset(dst, 0xff, len);
        s->busy = 0;
        s->out_remaining = s->out_remaining > n ? s->out_remaining - n : 0;
        if (s->out_remaining == 0) { s->read_failed = 0; s->focus_flag = 1; return 0; }
        if (s->last_error == 0x67) { free_pack_buf(s); return 0; }
        return 1;
    }
    if (s->mirror) dse5400_logf(s, 1, "mirror flag set: image is horizontally flipped");
    s->busy = 0;
    return 1;
}

/* StopScan */
int avl_stop_scan(dse5400 *s)
{
    s->busy = 1;
    free_pack_buf(s);
    int ok = av_release(s);
    s->need_release = !ok;
    s->scanning = 0;
    s->busy = 0;
    return ok;
}

/* ------------------------------------------------------------ firmware */

/* InternalDownLoadFirmware [0x128dc4..0x128e14]:
 * FS-V4 searches for "FS-V4" (5 bytes) and reads version at match + 0x10. */
int avl_download_firmware(dse5400 *s, const char *path, int *downloaded)
{
    *downloaded = 0;
    uint8_t st[0x22] = { 0 };
    if (!av_read(s, DT_FIRMWARE, sizeof st, st)) return 0;
    dse5400_logf(s, 2, "firmware status byte %02x", st[0]);
    if (st[0] == 0) return 1;
    uint8_t q[96] = { 0 };
    av_inquiry(s, q);
    FILE *f = path ? fopen(path, "rb") : NULL;
    if (!f) { s->last_error = AVE_FW_FILE; return 0; }
    fseek(f, 0, SEEK_END);
    long size = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (size <= 0 || size > 0x80000) { fclose(f); s->last_error = AVE_FW_FILE; return 0; }
    uint8_t *img = malloc((size_t)size + 4);
    if (!img || fread(img, 1, (size_t)size, f) != (size_t)size) {
        free(img);
        fclose(f);
        s->last_error = AVE_FW_READ;
        return 0;
    }
    fclose(f);
    long i = 0;
    while (i < size && !(i + 5 <= size && memcmp(img + i, DSE5400_FW_PRODUCT_ID, 5) == 0)) i++;
    long v = i + 0x10; /* FS-V4 version offset relative to "FS-V4" */
    int newer_or_same = 1;
    if (i < size && v + 3 < size) {
        if (img[v] < q[32]) newer_or_same = 0;
        else if (img[v] == q[32]) {
            if (img[v + 2] < q[34]) newer_or_same = 0;
            else if (img[v + 2] == q[34] && img[v + 3] < q[35]) newer_or_same = 0;
        }
    } else if (i >= size) {
        free(img);
        s->last_error = AVE_FW_FILE;
        return 0;
    }
    if (!newer_or_same) {
        free(img);
        av_test_unit_ready(s);
        av_delay_ticks(0xb4);
        return 1;
    }
    uint32_t sum = 0;
    for (long k = 0; k < size; k++) sum += img[k];
    put_le32(img + size, sum);
    dse5400_logf(s, 1, "downloading firmware %s (%ld bytes)", path, size);
    av_send(s, DT_FIRMWARE, 0, (uint32_t)size + 4, img);
    int ok = av_test_unit_ready(s);
    av_delay_ticks(0xb4);
    free(img);
    *downloaded = 1;
    return ok;
}
