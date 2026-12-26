/*
 * High level scanner control for Minolta DiMAGE Scan Elite 5400 (FS-V4,
 * Model 2890, product_type = 11): port of CBaseScannerAVI / CBaseMethod2890
 * (DS116E MFSBaseLib) and MFSLib exposure, Grain Dissolver coupling, and
 * autofocus (AutoFocus, FocusAE, FocusScan, IsDiffuserOn).
 */
#include "dse5400_internal.h"
#include "ir_clean.h"

#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

/* Scan modes of MFSLineScanSetting[0] */
enum { MODE_FINAL = 0, MODE_PREVIEW = 1, MODE_INDEX = 2, MODE_FOCUS = 3 };

/* MFSFilmType bits: 1 posi, 2 nega, 4 color */
static int film_type_code(dse5400_film f)
{
    switch (f) {
    case DSE5400_FILM_POSITIVE_COLOR: return 5;
    case DSE5400_FILM_NEGATIVE_COLOR: return 6;
    case DSE5400_FILM_POSITIVE_BW:    return 9;
    case DSE5400_FILM_NEGATIVE_BW:    return 10;
    }
    return 5;
}
static int is_nega(int t)  { return (t >> 1) & 1; }
static int is_color(int t) { return (t & 4) || t == 0x400 || t == 0x100; }

/* CBaseMethod2890::GetImageAbility [0x11b090]: 35 mm only (no APS). */
typedef struct { uint32_t w, h; uint16_t dpi; } ability_area;
static void image_ability(ability_area a[4])
{
    a[0] = (ability_area){ DSE5400_MAX_PIXELS,     DSE5400_MAX_LINES,     DSE5400_OPTICAL_DPI }; /* 5232x7800 @ 5400 */
    a[1] = (ability_area){ DSE5400_PREVIEW_PIXELS, DSE5400_PREVIEW_LINES, DSE5400_PREVIEW_DPI }; /* 654x975 @ 675 */
    a[2] = (ability_area){ DSE5400_INDEX_PIXELS,   DSE5400_INDEX_LINES,   DSE5400_INDEX_DPI };   /* 163x243 @ 168 */
    a[3] = (ability_area){ DSE5400_MAX_PIXELS,     DSE5400_MAX_LINES,     DSE5400_OPTICAL_DPI }; /* 5232x7800 @ 5400 */
}

/* Everything CBaseScannerAVI needs from an MFSLineScanSetting */
typedef struct {
    int mode;               /* [0] */
    int film;               /* [2] film type code */
    uint16_t frame;         /* [3] */
    uint32_t x, y, w, h;    /* [4..7] */
    uint16_t dpi;           /* [8] */
    int gray;               /* [9] == 4 */
    int depth16;            /* byte 0x22 == 2 */
    uint8_t samples;        /* byte 0x5c */
    double exp[4];          /* +0x60 exposure factors */
    double cap[4];          /* +0x80 AE/standard gain (exposure cap base) */
    int16_t focus;          /* +0xa0 */
    int manual_focus_keep;  /* 1: send focus = -0x8000, desc[62] |= 0x02 */
    int gd_on;              /* Grain Dissolver / diffuser enabled (+0xa4) */
    int ir_on;              /* SPF_IR enabled */
    int unlimited;          /* host extension: no software exposure cap (HDR) */
} line_setting;

/* ----------------------------------------------------- GD coupling helper */

/* Mirrors MFSLib::IsDiffuserOn [0x114d50] with Advanced override toggle:
 *   AUTO: ON when IR/ICE is active on color film with w >= 64 && h >= 64
 *         (excluded during index scans).
 *   ON  : force Grain Dissolver ON.
 *   OFF : force Grain Dissolver OFF. */
int dse5400_gd_effective(const dse5400_scan_params *p)
{
    if (!p) return 0;
    if (p->gd_mode == DSE5400_GD_ON) return 1;
    if (p->gd_mode == DSE5400_GD_OFF) return 0;
    int t = film_type_code(p->film);
    int ir = (p->ir_mode != DSE5400_IR_OFF) || p->ir_capture_only;
    int size_ok = (p->w == 0 || p->w >= 64) && (p->h == 0 || p->h >= 64);
    return (ir && is_color(t) && size_ok) ? 1 : 0;
}

/* ------------------------------------------------------- logging & cancel */

void dse5400_set_log(dse5400 *s, dse5400_log_fn fn, void *ud, int verbose)
{
    s->log = fn;
    s->log_ud = ud;
    s->verbose = verbose;
}

void dse5400_set_firmware_path(dse5400 *s, const char *path)
{
    snprintf(s->firmware_path, sizeof s->firmware_path, "%s", path ? path : "");
}

void dse5400_set_cancel_cb(dse5400 *s, dse5400_cancel_fn cb, void *ud)
{
    if (!s) return;
    s->cancel_cb = cb;
    s->cancel_ud = ud;
}

void dse5400_request_cancel(dse5400 *s)
{
    if (s) s->cancelled = 1;
}

void dse5400_clear_cancel(dse5400 *s)
{
    if (s) s->cancelled = 0;
}

int dse5400_last_error(dse5400 *s) { return s->last_error; }

const char *dse5400_strerror(int status)
{
    switch (status) {
    case DSE5400_OK: return "success";
    case DSE5400_ERR_IO: return "USB communication failed";
    case DSE5400_ERR_SCANNER: return "scanner reported an error";
    case DSE5400_ERR_PARAM: return "invalid parameter";
    case DSE5400_ERR_NOMEM: return "out of memory";
    case DSE5400_ERR_NO_HOLDER: return "no film holder inserted";
    case DSE5400_ERR_WRONG_HOLDER: return "film holder does not match the requested film format";
    case DSE5400_ERR_NO_FRAME: return "frame number exceeds the holder";
    case DSE5400_ERR_CANCELLED: return "cancelled";
    case DSE5400_ERR_FIRMWARE: return "firmware update failed";
    case DSE5400_ERR_BUSY: return "scanner is in use by another process";
    }
    return "unknown error";
}

const char *dse5400_scanner_error_text(int code)
{
    switch (code) {
    case 0x00: return "no error";
    case 0x67: return "holder / film transport error";
    case 0x68: return "holder position error";
    case 0x69: return "film holder error";
    case 0x73: return "lamp error";
    case 0x7b: return "general scanner error";
    case 0x7f: return "out of memory";
    case 0x81: case 0x9b: return "scanner hardware error";
    case 0x83: return "USB timeout";
    case 0x96: case 0xa2: return "scanner busy";
    case 0x97: return "invalid scan parameter";
    case 0x98: return "out of memory";
    case 0x9a: return "REQUEST SENSE failed";
    case 0x9f: return "not scanning";
    case 0xa4: return "communication error";
    case 0xa6: case 0xfa: return "firmware file error";
    case 0xc8: return "mechanical error (0)";
    case 0xc9: return "mechanical error (1)";
    case 0xca: return "mechanical error (2)";
    case 0xcb: return "mechanical error (3)";
    case 0xcc: return "frame out of range";
    case 0xcd: return "mechanical error (5)";
    case 0xce: return "mechanical error (6)";
    case 0xcf: return "mechanical error (7)";
    case 0xd0: return "mechanical error (8)";
    case 0xd1: return "film holder inserted incorrectly";
    case 0xd2: return "FS-V4 scanner error (0x80/0x06)";
    case AVE_CANCELLED: return "cancelled";
    }
    return "scanner error";
}

static int fail(dse5400 *s)
{
    if (s->last_error == AVE_CANCELLED) return DSE5400_ERR_CANCELLED;
    return s->last_error == 0x83 ? DSE5400_ERR_IO : DSE5400_ERR_SCANNER;
}

/* --------------------------------------------------------------- lifecycle */

int dse5400_open_transport(dse5400 **out, dse5400_transport *t)
{
    dse5400 *s = calloc(1, sizeof *s);
    if (!s) return DSE5400_ERR_NOMEM;
    s->t = t;
    s->verbose = 1;
    avl_initialize_driver(s);
    *out = s;
    return DSE5400_OK;
}

int dse5400_open_usb(dse5400 **out, char *err, size_t errlen)
{
    errno = 0;
    dse5400_transport *t = dse5400_usb_open(err, errlen);
    if (!t) return (errno == EWOULDBLOCK || errno == EAGAIN) ? DSE5400_ERR_BUSY : DSE5400_ERR_IO;
    return dse5400_open_transport(out, t);
}

int dse5400_open_usb_nb(dse5400 **out, char *err, size_t errlen)
{
    errno = 0;
    dse5400_transport *t = dse5400_usb_open_nb(err, errlen);
    if (!t) return (errno == EWOULDBLOCK || errno == EAGAIN) ? DSE5400_ERR_BUSY : DSE5400_ERR_IO;
    return dse5400_open_transport(out, t);
}

int dse5400_open_ex(const char *path, int nonblock, dse5400 **out, char *err, size_t errlen)
{
    if (path && strcmp(path, "sim") == 0) {
        dse5400_transport *t = dse5400_sim_open(getenv("DSE5400_FIRMWARE"), err, errlen);
        if (!t) return DSE5400_ERR_IO;
        return dse5400_open_transport(out, t);
    }
    return nonblock ? dse5400_open_usb_nb(out, err, errlen) : dse5400_open_usb(out, err, errlen);
}

void dse5400_close(dse5400 *s)
{
    if (!s) return;
    if (s->scanning) avl_stop_scan(s);
    free(s->pack_buf);
    free(s->ir_pack_buf);
    free(s->prev_rgb);
    free(s->accum);
    free(s->ae_cache.tab);
    if (s->t) s->t->close(s->t);
    free(s);
}

/* -------------------------------------------------------------- queries */

int dse5400_get_info(dse5400 *s, dse5400_info *info)
{
    memset(info, 0, sizeof *info);
    if (!s->ability_valid && !avl_get_scanner_ability(s)) return fail(s);
    const uint8_t *q = s->inquiry;
    memcpy(info->vendor, q + 8, 8);
    memcpy(info->product, q + 16, 16);
    memcpy(info->revision, q + 32, 4);
    for (int i = 7; i >= 0 && info->vendor[i] == ' '; i--) info->vendor[i] = 0;
    for (int i = 15; i >= 0 && info->product[i] == ' '; i--) info->product[i] = 0;
    info->optical_dpi = s->ab.optical;
    info->max_pixels = s->ab.max_pixels;
    info->max_lines = s->ab.max_lines;
    memcpy(info->inquiry, q, 96);
    return DSE5400_OK;
}

static dse5400_holder holder_from_raw(int t)
{
    switch (t) {
    case 0:    return DSE5400_HOLDER_NONE;
    case 2:    return DSE5400_HOLDER_STRIP; /* FH-M10 */
    case 3:    return DSE5400_HOLDER_SLIDE; /* FH-S10 */
    case 0xff: return DSE5400_HOLDER_NONE;
    }
    return DSE5400_HOLDER_UNKNOWN;
}

int dse5400_get_holder(dse5400 *s, dse5400_holder_info *h)
{
    uint8_t b[8];
    memset(h, 0, sizeof *h);
    int ok = avl_read_holder(s, b);
    h->raw_type = b[0];
    h->holder = holder_from_raw(b[0]);
    h->current_frame = b[1];
    switch (h->holder) {
    case DSE5400_HOLDER_STRIP: h->frames = 6; break;
    case DSE5400_HOLDER_SLIDE: h->frames = 4; break;
    default: h->frames = 0; break;
    }
    s->holder_type = b[0];
    s->frame_count = b[2];
    if (!ok) return b[0] == 0xff ? DSE5400_ERR_NO_HOLDER : fail(s);
    return DSE5400_OK;
}

int dse5400_read_button(dse5400 *s, int *pressed)
{
    if (!s || !pressed) return DSE5400_ERR_PARAM;
    if (!avl_read_button(s, pressed)) return fail(s);
    return DSE5400_OK;
}

/* ---------------------------------------------------------- bring-up */

/* UpdateSetupData [0x10bf94..0x10bfdc]: 42-byte FS-V4 calibration format. */
static int update_setup_data(dse5400 *s)
{
    uint8_t fmt[CAL_FMT_LEN];
    if (!avl_get_calibration_format(s, fmt)) return 0;
    s->base_exp[0] = le16(fmt + 21);
    s->base_exp[1] = le16(fmt + 23);
    s->base_exp[2] = le16(fmt + 25);
    s->max_exp = le16(fmt + 27);
    s->min_exp = le16(fmt + 29);
    s->cal_extra[0] = le16(fmt + 0x21);
    s->cal_extra[1] = le16(fmt + 0x23);
    s->cal_extra[2] = le16(fmt + 0x25);
    s->cal_extra[3] = fmt[0x27];
    dse5400_logf(s, 2, "exposure base %u/%u/%u, range %u..%u",
                 s->base_exp[0], s->base_exp[1], s->base_exp[2], s->min_exp, s->max_exp);
    return 1;
}

static int do_setup_scanner(dse5400 *s, dse5400_progress_fn cb, void *ud)
{
    if (s->base_state == 1) {
        if (cb) cb(ud, "initializing scanner", -1);
        if (!avl_initialize_scanner_cb(s, cb, ud)) return 0;
        s->setup_done = 1;
    }
    if (s->base_state == 3) {
        if (cb) cb(ud, "calibrating (DoSetupV4)", -1);
        if (!avl_do_setup_v4(s, cb, ud)) return 0;
    }
    s->base_state = 2;
    return update_setup_data(s);
}

int dse5400_initialize(dse5400 *s, int allow_fw, dse5400_progress_fn cb, void *ud)
{
    /* Opt-in only firmware update check (off by default) */
    if (!s->firmware_checked) {
        s->firmware_checked = 1;
        if (allow_fw && s->firmware_path[0]) {
            int dl = 0;
            if (cb) cb(ud, "checking firmware", -1);
            if (!avl_download_firmware(s, s->firmware_path, &dl)) {
                dse5400_logf(s, 1, "firmware check failed: %s", dse5400_scanner_error_text(s->last_error));
                if (dl) return DSE5400_ERR_FIRMWARE;
            } else if (dl) {
                dse5400_logf(s, 1, "firmware downloaded");
            }
        }
    }
    s->ae_cache.valid = 0;
    avl_initialize_driver(s);
    s->speed_mode = 1;
    if (!avl_find_scanner(s)) return fail(s);
    if (!avl_check_scanner_state(s, 2, &s->base_state)) return fail(s);
    if (!avl_get_scanner_ability(s)) return fail(s);
    if (s->base_state == 0) {
        s->base_state = 1;
        if (!avl_find_scanner(s)) { s->base_state = 0; return fail(s); }
        if (!avl_check_scanner_state(s, 1, &s->base_state)) return fail(s);
    }
    dse5400_logf(s, 2, "scanner state %u", s->base_state);
    if (s->base_state == 1 || s->base_state == 3) {
        if (!do_setup_scanner(s, cb, ud)) return fail(s);
    } else if (!update_setup_data(s)) {
        return fail(s);
    }
    s->carriage_out = 0;
    return DSE5400_OK;
}

static int scan_calibration_check(dse5400 *s)
{
    if (!avl_check_scanner_state(s, 2, &s->base_state)) return 0;
    if (s->base_state == 3 || s->base_state == 0) {
        if (s->base_state == 0) s->base_state = 1;
        return do_setup_scanner(s, NULL, NULL);
    }
    if (!s->have_shading) {
        s->base_state = 3;
        return do_setup_scanner(s, NULL, NULL);
    }
    return 1;
}

/* ------------------------------------------------------------- mechanics */

int dse5400_select_frame(dse5400 *s, int frame)
{
    if (frame < 1 || frame > 6) return DSE5400_ERR_PARAM;
    dse5400_holder_info h;
    int r = dse5400_get_holder(s, &h);
    if (r) return r;
    if (h.holder == DSE5400_HOLDER_NONE) return DSE5400_ERR_NO_HOLDER;
    if (frame > h.frames) return DSE5400_ERR_NO_FRAME;
    if (!avl_send_holder_control(s, (uint8_t)frame)) return fail(s);
    return DSE5400_OK;
}

int dse5400_eject(dse5400 *s)
{
    s->ae_cache.valid = 0;
    if (!avl_send_holder_control(s, 0xff)) return fail(s);
    s->carriage_out = 0;
    return DSE5400_OK;
}

int dse5400_home(dse5400 *s)
{
    if (s->scanning && !avl_stop_scan(s)) return fail(s);
    if (!avl_paper_feed(s) && s->last_error != 0 && s->last_error != 0x96 && s->last_error != 0xa2)
        return fail(s);
    s->carriage_out = 0;
    return DSE5400_OK;
}

int dse5400_reset(dse5400 *s, int seconds)
{
    if (s->scanning) avl_stop_scan(s);
    s->ae_cache.valid = 0;
    avl_reset_to_initial_state(s, 0);
    for (int t = 0; t < seconds * 2; t++) {
        if (dse5400i_should_cancel(s)) { s->last_error = AVE_CANCELLED; return DSE5400_ERR_CANCELLED; }
        if (av_test_unit_ready(s)) {
            s->base_state = 0;
            s->carriage_out = 0;
            return DSE5400_OK;
        }
        av_delay_ticks(30);
    }
    return fail(s);
}

int dse5400_set_focus(dse5400 *s, int pos)
{
    if (pos < -DSE5400_FOCUS_HW_LIMIT || pos > DSE5400_FOCUS_HW_LIMIT) return DSE5400_ERR_PARAM;
    if (!avl_set_optical_control(s, (int16_t)pos, 0)) return fail(s);
    return DSE5400_OK;
}

/* Audit Fix #12: safe clamped relative focus nudge for probe --stage 2 */
int dse5400_focus_nudge(dse5400 *s, int delta, int *new_pos)
{
    if (!s) return DSE5400_ERR_PARAM;
    if (delta > DSE5400_FOCUS_NUDGE_MAX) delta = DSE5400_FOCUS_NUDGE_MAX;
    if (delta < -DSE5400_FOCUS_NUDGE_MAX) delta = -DSE5400_FOCUS_NUDGE_MAX;
    int target = (int)s->last_focus + delta;
    if (target > DSE5400_FOCUS_HALF) target = DSE5400_FOCUS_HALF;
    if (target < -DSE5400_FOCUS_HALF) target = -DSE5400_FOCUS_HALF;
    if (!avl_set_optical_control(s, (int16_t)target, 0)) return fail(s);
    if (new_pos) *new_pos = target;
    return DSE5400_OK;
}

/* -------------------------------------------------------- exposure model */

/* GetStdGain (DS116E MFSLib 0x142dc0) */
void dse5400_film_default_exposure(dse5400_film film, double e[3])
{
    int t = film_type_code(film);
    e[0] = e[1] = e[2] = 1.0;
    if (!is_nega(t)) {
        for (int i = 0; i < 3; i++) e[i] /= 0.7;
    } else if (is_color(t)) {
        e[0] /= 0.65;
        e[1] /= 0.3;
        e[2] /= 0.2;
    }
}

/* GetAEGain (DS116E MFSLib 0x142dc0) */
static void ae_gain(int t, double e[3])
{
    e[0] = e[1] = e[2] = 1.0;
    if (is_nega(t) && is_color(t)) {
        e[0] /= 0.65;
        e[1] /= 0.3;
        e[2] /= 0.2;
    }
}

static int is_posi_std_exp(const double e[3])
{
    const double std = 1.0 / 0.7;
    return e[0] == std && e[1] == std && e[2] == std;
}

/* GetMaxExpTime using CBaseMethod2890::GetAddDtg = {3.04, 2.98, 2.5} [0x11c5d0] */
static uint32_t max_exp_time(dse5400 *s, const line_setting *ls)
{
    static const double add[3] = { 3.04, 2.98, 2.5 };
    uint32_t lim = s->max_exp;
    if (ls->mode == MODE_INDEX || ls->mode < 0 || ls->mode > 3) return lim;
    if (ls->mode == MODE_FOCUS) lim = 25000;
    if (is_color(ls->film)) {
        uint32_t t[3];
        for (int c = 0; c < 3; c++) {
            t[c] = (uint32_t)(ls->exp[c] * (double)s->base_exp[c]);
            double r;
            if (ls->mode == MODE_PREVIEW || ls->mode == MODE_FOCUS) {
                r = (double)t[c] / (double)lim;
                if (r < 2.0) r = 2.0;
            } else if (!is_nega(ls->film)) {
                r = 1.0;
            } else {
                r = (t[c] > lim ? (double)t[c] / (double)lim : 1.0) + add[c];
            }
            t[c] = (uint32_t)((double)t[c] / r);
        }
        lim = t[0];
        if (t[1] > lim) lim = t[1];
        if (t[2] > lim) lim = t[2];
    }
    if (s->max_exp < lim) lim = s->max_exp;
    return lim;
}

/* CheckGainLimit using CBaseMethod2890::GetControllableExpGain = 3.03 [0x11c680] */
static void check_gain_limit(dse5400 *s, line_setting *ls, double dg[3])
{
    static const double capmul[3] = { 3.03, 3.03, 3.03 };
    uint32_t lim = s->max_exp;
    const uint32_t lo = s->min_exp + 10u;
    dg[0] = dg[1] = dg[2] = 1.0;
    if ((ls->mode == MODE_FINAL && is_nega(ls->film) && is_color(ls->film)) ||
        (ls->mode == MODE_PREVIEW && is_color(ls->film)) ||
        (ls->mode == MODE_FOCUS && s->carriage_out)) {
        lim = max_exp_time(s, ls);
        if (lim < lo) lim = lo;
    }
    for (int c = 0; c < 3; c++) {
        uint32_t base = is_color(ls->film) ? s->base_exp[c] : s->base_exp[1];
        uint32_t t = (uint32_t)(ls->exp[c] * (double)base);
        double f = ls->exp[c], g = 1.0;
        if (s->base_exp[c]) {
            if (t > lim) { g = (double)t / lim; f = (double)lim / s->base_exp[c]; }
            else if (t < lo) { g = (double)t / lo; f = (double)lo / s->base_exp[c]; }
        }
        if (ls->mode == MODE_FINAL && !ls->unlimited) {
            double cap = ls->cap[c] * capmul[c];
            if (cap < f) { g *= f / cap; f = cap; }
        }
        if (g != 1.0) { ls->exp[c] = f; dg[c] = g; }
        if (!is_color(ls->film)) break;
    }
}

/* -------------------------------------------- AV scan parameter assembly */

/* GetAVLibScanParameter + CheckAVExtParameter (FS-V4) */
static void av_scan_parameter(const line_setting *ls, sp_t *p)
{
    memset(p, 0, sizeof *p);
    p->flags = 0x9000;
    if (ls->gray) {
        p->mode = 2;
        p->bits = ls->depth16 ? 0x10 : 8;
    } else {
        p->mode = 4;
        p->bits = ls->depth16 ? 0x30 : 0x18;
    }
    ability_area a[4];
    image_ability(a);
    uint16_t w = 0, h = 0;
    switch (ls->mode) {
    case MODE_PREVIEW:
        p->xres = p->yres = ls->dpi ? ls->dpi : a[1].dpi;
        w = ls->w ? (uint16_t)ls->w : (uint16_t)a[1].w;
        h = ls->h ? (uint16_t)ls->h : (uint16_t)a[1].h;
        break;
    case MODE_INDEX:
        p->xres = p->yres = a[2].dpi;
        w = (uint16_t)a[2].w;
        h = (uint16_t)a[2].h;
        break;
    default:
        p->xres = p->yres = ls->dpi;
        w = (uint16_t)ls->w;
        h = (uint16_t)ls->h;
        break;
    }
    if (ls->samples != 1 && ls->mode != MODE_FOCUS) {
        p->multi_sample = ls->samples;
        p->flags |= SPF_MULTISAMPLE;
    }
    if (ls->ir_on && ls->mode != MODE_FOCUS && ls->mode != MODE_INDEX) {
        p->flags |= SPF_IR;
    }
    p->ulx = (uint16_t)ls->x;
    p->uly = (uint16_t)ls->y;
    p->width = w;
    p->length = h;
    p->flags |= SPF_BASE2400;
    p->pixels = w;
    p->lines = h;
    p->focus = ls->manual_focus_keep ? (int16_t)DSE5400_FOCUS_KEEP : ls->focus;
    p->manual_focus_keep = (uint8_t)(ls->manual_focus_keep || ls->focus == DSE5400_FOCUS_KEEP);
    p->diffuser_on = (uint8_t)(ls->gd_on && ls->mode != MODE_INDEX);
    p->diffuser_bits = p->diffuser_on ? 0x04 : 0x00;
    p->halftone = 1;
    p->highlight = 0xff;
    p->exp_r = p->exp_g = p->exp_b = 100;
    p->exp_ir = (uint8_t)(ls->exp[3] > 0 ? (int)(100.0 * ls->exp[3]) : 100);
    if (ls->gray) {
        p->exp_r = p->exp_g = p->exp_b = (uint16_t)(int)(100.0 * ls->exp[0]);
        p->mode = 2;
    } else {
        p->exp_r = (uint16_t)(int)(100.0 * ls->exp[0]);
        p->exp_g = (uint16_t)(int)(100.0 * ls->exp[1]);
        p->exp_b = (uint16_t)(int)(100.0 * ls->exp[2]);
        p->mode = 4;
    }
    if (!is_posi_std_exp(ls->exp)) p->nonstd_dark = (ls->mode == MODE_FINAL);
    p->is_aps = 0; /* Elite 5400: 35mm only */
    p->film_flag = (ls->film == 6 || ls->film == 10);
    p->focus_mode = (ls->mode == MODE_FOCUS);
    /* SetScanParameterV4 snaps any final_scan==1 > 1350 dpi to 5400 dpi.
     * Keep final_scan=1 for 5400 dpi scans; lower native steps (675/1350/2700)
     * use final_scan=0 so the scanner honors the requested native step. */
    p->final_scan = (ls->mode == MODE_FINAL && ls->dpi >= DSE5400_OPTICAL_DPI);
    p->flags |= SPF_FOCUS;
}

/* ------------------------------------------------------- digital gain */

static void apply_gain16(uint16_t *px, size_t n, int ch, const double g[3])
{
    for (int c = 0; c < ch; c++) {
        if (g[c] == 1.0) continue;
        for (size_t i = (size_t)c; i < n; i += (size_t)ch) {
            uint32_t v = (uint32_t)(g[c] * px[i] + 0.5);
            px[i] = (uint16_t)(v > 0xffff ? 0xffff : v);
        }
    }
}

/* --------------------------------------------------------- the scan loop */

typedef struct {
    dse5400_progress_fn cb;
    void *ud;
    const char *stage;
} progress;

/* SetWindow + StartScan + read 'lines' lines + StopScan.
 * For ir_on scans, unpacks [R,G,B,IR] directly into rgb_out (3 ch) and
 * ir_out (1 ch 16-bit), avoiding a full-frame 4-ch duplicate allocation. */
static int line_scan(dse5400 *s, line_setting *ls, uint8_t *out, uint16_t *ir_out, float *fout,
                     size_t stride, uint32_t lines, const double dg[3], progress *pg)
{
    sp_t p;
    av_scan_parameter(ls, &p);
    if (!avl_set_scan_parameter(s, &p)) return 0;
    if (!avl_start_scan(s)) {
        int e = s->last_error;
        avl_stop_scan(s);
        s->last_error = e ? e : AVE_GENERIC;
        return 0;
    }

    const int ch = ls->gray ? 1 : 3;
    const int ir_on = s->ir_mode != 0;
    const uint32_t lb_rgb = s->gray_from_color ? s->line_bytes / 3u : s->line_bytes;
    const uint32_t lb_read = ir_on ? (s->gray_from_color ? lb_rgb * 2u : (lb_rgb / 3u) * 4u) : lb_rgb;
    const uint32_t spl_rgb = lb_rgb / 2u;
    const uint32_t px_per_line = (uint32_t)(ch ? spl_rgb / (uint32_t)ch : 0);
    const unsigned samples = p.multi_sample ? p.multi_sample : 1u;
    /* MFSLib::MultiSampleScan [0x110c7c]: count >>= 1 for RGBI (min 1) */
    const unsigned host_samples = (ir_on && samples > 1u) ? (samples >> 1) : samples;
    const uint32_t chunk_lines = host_samples > 1u ? 1u : (lb_read ? (256u * 1024u) / lb_read + 1u : 1u);

    uint16_t *ms = host_samples > 1u ? malloc((size_t)lb_read * host_samples) : NULL;
    uint16_t *stage = (ir_on || (fout && host_samples == 1u)) ? malloc((size_t)lb_read * chunk_lines) : NULL;
    uint32_t done = 0;
    int ok = 1;
    if ((host_samples > 1u && !ms) || ((ir_on || (fout && host_samples == 1u)) && !stage)) {
        s->last_error = AVE_NOMEM;
        ok = 0;
    }
    float fg[3];
    for (int c = 0; c < 3; c++) fg[c] = (float)(dg[c] / 65535.0);

    while (ok && done < lines) {
        if (dse5400i_should_cancel(s)) { s->last_error = AVE_CANCELLED; ok = 0; break; }
        uint32_t n = lines - done < chunk_lines ? lines - done : chunk_lines;
        uint8_t *dst = out ? out + (size_t)done * stride : NULL;
        float *fdst = fout ? (float *)((uint8_t *)fout + (size_t)done * stride) : NULL;

        if (host_samples > 1u) {
            for (unsigned k = 0; k < host_samples && ok; k++) {
                if (dse5400i_should_cancel(s)) { s->last_error = AVE_CANCELLED; ok = 0; break; }
                if (!avl_read_scan(s, (uint8_t *)ms + (size_t)k * lb_read, lb_read) || s->read_failed)
                    ok = 0;
            }
            if (!ok) break;
            if (ir_on) {
                const uint32_t read_spl = lb_read / 2u;
                const uint32_t rch = (uint32_t)ch + 1u;
                for (uint32_t x = 0; x < px_per_line; x++) {
                    for (int c = 0; c < ch; c++) {
                        double m = dse5400_robust_mean16(ms + (size_t)x * rch + (size_t)c, host_samples, read_spl);
                        if (fdst) fdst[(size_t)x * (size_t)ch + (size_t)c] = (float)m * fg[c];
                        else ((uint16_t *)dst)[(size_t)x * (size_t)ch + (size_t)c] = (uint16_t)(m + 0.5);
                    }
                    if (ir_out) {
                        double mir = dse5400_robust_mean16(ms + (size_t)x * rch + (size_t)ch, host_samples, read_spl);
                        ir_out[(size_t)done * px_per_line + x] = (uint16_t)(mir + 0.5);
                    }
                }
                if (dst && ls->depth16) apply_gain16((uint16_t *)dst, spl_rgb, ch, dg);
            } else {
                for (uint32_t i = 0; i < spl_rgb; i++) {
                    double m = dse5400_robust_mean16(ms + i, host_samples, spl_rgb);
                    if (s->dbg_var) {
                        double v = 0;
                        for (unsigned k = 0; k < host_samples; k++) {
                            double d = ms[(size_t)k * spl_rgb + i] - m;
                            v += d * d;
                        }
                        s->dbg_var[(size_t)done * spl_rgb + i] =
                            (float)(v / (host_samples - 1u) / (65535.0 * 65535.0));
                    }
                    if (s->dbg_dev)
                        s->dbg_dev[(size_t)done * spl_rgb + i] = (float)((ms[i] - m) / 65535.0);
                    if (fdst) fdst[i] = (float)m * fg[i % (uint32_t)ch];
                    else ((uint16_t *)dst)[i] = (uint16_t)(m + 0.5);
                }
                if (dst && ls->depth16) apply_gain16((uint16_t *)dst, spl_rgb, ch, dg);
            }
        } else if (ir_on) {
            if (!avl_read_scan(s, stage, n * lb_read) || s->read_failed) { ok = 0; break; }
            if (s->ir_crosstalk_k > 0.0 && ch == 3) {
                for (uint32_t y = 0; y < n; y++)
                    avl_correct_ir_shd(s, stage + (size_t)y * px_per_line * 4u, px_per_line,
                                       s->ulx5400, s->xsub ? s->xsub : 1u,
                                       ls->gd_on, s->double_clock, p.nonstd_dark);
            }
            const uint32_t rch = (uint32_t)ch + 1u;
            for (uint32_t y = 0; y < n; y++) {
                const uint16_t *src = stage + (size_t)y * px_per_line * rch;
                if (fdst) {
                    float *fr = fdst + (size_t)y * (stride / sizeof(float));
                    for (uint32_t x = 0; x < px_per_line; x++)
                        for (int c = 0; c < ch; c++)
                            fr[(size_t)x * (size_t)ch + (size_t)c] = src[(size_t)x * rch + (size_t)c] * fg[c];
                } else {
                    uint16_t *dr = (uint16_t *)(dst + (size_t)y * stride);
                    for (uint32_t x = 0; x < px_per_line; x++)
                        for (int c = 0; c < ch; c++)
                            dr[(size_t)x * (size_t)ch + (size_t)c] = src[(size_t)x * rch + (size_t)c];
                    if (ls->depth16) apply_gain16(dr, spl_rgb, ch, dg);
                }
                if (ir_out) {
                    uint16_t *ir_row = ir_out + (size_t)(done + y) * px_per_line;
                    for (uint32_t x = 0; x < px_per_line; x++)
                        ir_row[x] = src[(size_t)x * rch + (size_t)ch];
                }
            }
        } else if (fdst) {
            if (!avl_read_scan(s, stage, n * lb_rgb) || s->read_failed) { ok = 0; break; }
            for (size_t i = 0; i < (size_t)n * spl_rgb; i++)
                fdst[i] = stage[i] * fg[i % (uint32_t)ch];
        } else {
            if (!avl_read_scan(s, dst, n * lb_rgb) || s->read_failed) { ok = 0; break; }
            if (ls->depth16) apply_gain16((uint16_t *)dst, (size_t)n * spl_rgb, ch, dg);
        }
        done += n;
        if (pg && pg->cb) pg->cb(pg->ud, pg->stage, (double)done / lines);
    }
    free(ms);
    free(stage);
    int e = s->last_error;
    if (!avl_stop_scan(s)) ok = 0;
    else if (!ok) s->last_error = e ? e : AVE_GENERIC;
    s->carriage_out = 1;
    return ok;
}

/* holder / film format check (35 mm strip FH-M10 / slide FH-S10 only) */
static int film_format_check(dse5400 *s, const line_setting *ls)
{
    dse5400_holder_info h;
    int r = dse5400_get_holder(s, &h);
    if (r) return r;
    switch (h.raw_type) {
    case 0xff: return DSE5400_ERR_NO_HOLDER;
    case 2: case 3:
        if (ls->frame > h.frames) return DSE5400_ERR_NO_FRAME;
        break;
    default:
        return DSE5400_ERR_WRONG_HOLDER;
    }
    return DSE5400_OK;
}

/* ------------------------------------------------------------ autofocus */

/* FocusMetric [0x136c10..0x136ea8]: |2v[i]-v[i-1]-v[i+1]| summed per channel,
 * weighted 3:6:1 / 10, divided by 256 for 16-bit, square-rooted. */
static uint32_t sharpness(const uint16_t *line, unsigned n)
{
    uint32_t sum[3] = { 0 };
    for (unsigned c = 0; c < 3; c++)
        for (unsigned i = 1; i + 1 < n; i++) {
            int v = 2 * (int)line[i * 3 + c] - (int)line[(i - 1) * 3 + c] - (int)line[(i + 1) * 3 + c];
            sum[c] += (uint32_t)(v < 0 ? -v : v);
        }
    uint32_t val = (sum[0] * 3u + sum[1] * 6u + sum[2]) / 10u;
    val /= 256u;
    return (uint32_t)sqrtf((float)val);
}

static double sharpness16(const uint16_t *line, unsigned n)
{
    static const double wt[3] = { 3, 6, 1 };
    double sum = 0, lvl = 0;
    for (unsigned c = 0; c < 3; c++)
        for (unsigned i = 1; i + 1 < n; i++) {
            int v = 2 * (int)line[i * 3 + c] - (int)line[(i - 1) * 3 + c] - (int)line[(i + 1) * 3 + c];
            sum += wt[c] * (v < 0 ? -v : v);
            lvl += wt[c] * line[i * 3 + c];
        }
    return sum / (lvl + 64.0 * n);
}

typedef struct {
    line_setting ls;
    double dg[3];
    int session;
    uint16_t line[256 * 3];
} af_state;

static int focus_read(dse5400 *s, af_state *af, int16_t pos, unsigned count, uint32_t *metric)
{
    if (dse5400i_should_cancel(s)) { s->last_error = AVE_CANCELLED; return 0; }
    if (!avl_set_optical_control(s, pos, 0)) return 0;
    const uint32_t lb = s->line_bytes;
    uint32_t acc[256 * 3] = { 0 };
    uint16_t tmp[256 * 3];
    if (lb > sizeof tmp) { s->last_error = AVE_PARAM; return 0; }
    for (unsigned k = 0; k < count; k++) {
        if (!avl_read_scan(s, tmp, lb) || s->read_failed) return 0;
        for (unsigned i = 0; i < lb / 2; i++) acc[i] += tmp[i];
    }
    for (unsigned i = 0; i < lb / 2; i++) af->line[i] = (uint16_t)(acc[i] / count);
    apply_gain16(af->line, lb / 2, 3, af->dg);
    if (metric) *metric = sharpness(af->line, lb / 6);
    return 1;
}

static int focus_scan(dse5400 *s, af_state *af, int16_t pos, unsigned count, uint32_t *metric)
{
    af->ls.focus = pos;
    af->ls.samples = (uint8_t)count;
    if (!af->session) {
        check_gain_limit(s, &af->ls, af->dg);
        sp_t p;
        av_scan_parameter(&af->ls, &p);
        p.lines = 1;
        p.multi_scan = (uint8_t)count;
        p.multi_lines = (uint16_t)af->ls.h;
        p.flags = (uint16_t)((p.flags & 0xf7ff) | 0x10a);
        if (!avl_set_scan_parameter(s, &p)) return 0;
        if (!avl_start_scan(s)) { avl_stop_scan(s); return 0; }
        af->session = 1;
    }
    return focus_read(s, af, pos, count, metric);
}

static int pre_focus_scan(dse5400 *s, af_state *af, int16_t pos)
{
    af->ls.focus = pos;
    af->ls.samples = 3;
    check_gain_limit(s, &af->ls, af->dg);
    sp_t p;
    av_scan_parameter(&af->ls, &p);
    p.lines = 1;
    p.flags |= 0x8c;
    if (!avl_set_scan_parameter(s, &p)) return 0;
    if (!avl_start_scan(s)) { avl_stop_scan(s); return 0; }
    int ok = focus_read(s, af, pos, 1, NULL);
    if (!avl_stop_scan(s)) ok = 0;
    return ok;
}

static int af_sweep(dse5400 *s, af_state *af, const int16_t *pos, int n, unsigned reads, double *m,
                    dse5400_progress_fn cb, void *ud, const char *stage)
{
    for (int i = 0; i < n; i++) {
        if (dse5400i_should_cancel(s)) { s->last_error = AVE_CANCELLED; return 0; }
        if (!focus_scan(s, af, pos[i], reads, NULL)) return 0;
        m[i] = sharpness16(af->line, s->line_bytes / 6u);
        dse5400_logf(s, 3, "focus %4d: %.5f", pos[i], m[i]);
        if (cb) cb(ud, stage, (double)(i + 1) / n);
    }
    return 1;
}

static double af_contrast(const double *m, int n)
{
    double v[64], mx = 0;
    for (int i = 0; i < n; i++) { v[i] = m[i]; if (m[i] > mx) mx = m[i]; }
    for (int i = 1; i < n; i++)
        for (int j = i; j > 0 && v[j - 1] > v[j]; j--) { double x = v[j]; v[j] = v[j - 1]; v[j - 1] = x; }
    double med = v[n / 2];
    return med > 0 ? mx / med : 0;
}

static int af_argmax(const double *m, int n)
{
    int b = 0;
    for (int i = 1; i < n; i++) if (m[i] > m[b]) b = i;
    return b;
}

/* Fast AF adapted to Elite 5400 bounds [-170, +170], backlash +20, GD shift -5 */
static int autofocus_fast(dse5400 *s, af_state *af, uint32_t frame_w, int gd_on, int *best_out,
                          dse5400_progress_fn cb, void *ud)
{
    enum { NC = 18, NF = 9 }; /* +170 .. -170 step -20 (18 pts) */
    int16_t cpos[NC];
    double mc[NC], bestc[NC], best_con = -1;
    uint32_t best_x = af->ls.x;
    for (int k = 0; k < NC; k++) cpos[k] = (int16_t)(DSE5400_FOCUS_HALF - 20 * k);
    const uint32_t cx = af->ls.x;
    const uint32_t off = frame_w / 4;
    uint32_t xs[3] = { cx, cx > off ? cx - off : 0, cx + off + 256 <= frame_w ? cx + off : frame_w - 256 };
    for (int wi = 0; wi < 3; wi++) {
        if (wi) {
            if (best_con >= 1.25) break;
            if (af->session) { avl_stop_scan(s); af->session = 0; }
            af->ls.x = xs[wi];
            dse5400_logf(s, 2, "autofocus: low contrast, trying window at x=%u", xs[wi]);
        }
        if (!focus_scan(s, af, (int16_t)(DSE5400_FOCUS_HALF + DSE5400_FOCUS_BACKLASH), 1, NULL)) return 0;
        av_delay_ticks(6);
        if (!af_sweep(s, af, cpos, NC, 1, mc, cb, ud, "autofocus (coarse)")) return 0;
        double con = af_contrast(mc, NC);
        if (con > best_con) { best_con = con; best_x = af->ls.x; memcpy(bestc, mc, sizeof mc); }
    }
    if (af->ls.x != best_x) {
        avl_stop_scan(s);
        af->session = 0;
        af->ls.x = best_x;
    }
    int ib = af_argmax(bestc, NC);
    int16_t c = cpos[ib];
    if (c > DSE5400_FOCUS_HALF - 20) c = DSE5400_FOCUS_HALF - 20;
    if (c < -DSE5400_FOCUS_HALF + 20) c = -DSE5400_FOCUS_HALF + 20;
    int16_t fpos[NF];
    double mf[NF];
    for (int k = 0; k < NF; k++) fpos[k] = (int16_t)(c + 20 - 5 * k);
    if (!focus_scan(s, af, (int16_t)(fpos[0] + DSE5400_FOCUS_BACKLASH), 1, NULL)) return 0;
    av_delay_ticks(6);
    if (!af_sweep(s, af, fpos, NF, 2, mf, cb, ud, "autofocus (fine)")) return 0;
    int jb = af_argmax(mf, NF);
    double best = fpos[jb];
    if (jb > 0 && jb < NF - 1 && mf[jb - 1] > 0 && mf[jb + 1] > 0) {
        double a = log(mf[jb - 1]), b0 = log(mf[jb]), cc = log(mf[jb + 1]);
        double den = a - 2 * b0 + cc;
        if (den < 0) best = fpos[jb] + 2.5 * (cc - a) / den;
    }
    int b = (int)lround(best);
    if (b > DSE5400_FOCUS_HALF) b = DSE5400_FOCUS_HALF;
    if (b < -DSE5400_FOCUS_HALF) b = -DSE5400_FOCUS_HALF;
    if (gd_on) {
        b += DSE5400_FOCUS_GD_SHIFT; /* -5 */
        if (b < -DSE5400_FOCUS_HALF) b = -DSE5400_FOCUS_HALF;
    }
    if (!focus_scan(s, af, (int16_t)(b + DSE5400_FOCUS_BACKLASH), 1, NULL)) return 0;
    av_delay_ticks(6);
    if (!focus_scan(s, af, (int16_t)b, 1, NULL)) return 0;
    dse5400_logf(s, 1, "autofocus: best position %d (contrast %.2f, gd %d)", b, best_con, gd_on);
    *best_out = b;
    return 1;
}

/* MFSLib::AutoFocus [0x101a94..0x10220c] for product_type == 11 (DS Elite5400):
 * focus_range = 340 ([-170, +170]), backlash = +20, coarse step -10 (35 pts,
 * mscan=3), fine best±25 step -1 (50 pts, mscan=3), GD shift -5 clamped >= -170,
 * cancel check per step (Audit Fixes #3 & #11). */
int dse5400_autofocus(dse5400 *s, const dse5400_scan_params *sp, int *best_out,
                      dse5400_progress_fn cb, void *ud)
{
    af_state af;
    memset(&af, 0, sizeof af);
    const int film = film_type_code(sp->film);
    const int gd_on = dse5400_gd_effective(sp);
    ability_area a[4];
    image_ability(a);
    af.ls.mode = MODE_FOCUS;
    af.ls.film = film;
    af.ls.frame = (uint16_t)(sp->frame > 0 ? sp->frame : 1);
    af.ls.dpi = a[0].dpi; /* 5400 */
    af.ls.w = 0x100;      /* 256 pixel line */
    af.ls.h = 1;
    af.ls.x = (a[0].w >> 1) - 128;
    af.ls.y = a[0].h >> 1;
    af.ls.gd_on = gd_on;
    if (sp->w && sp->h && sp->dpi) {
        uint32_t cx = (uint32_t)((sp->x + sp->w / 2) * ((double)DSE5400_OPTICAL_DPI / sp->dpi));
        uint32_t cy = (uint32_t)((sp->y + sp->h / 2) * ((double)DSE5400_OPTICAL_DPI / sp->dpi));
        if (cx < 128) cx = 128;
        if (cx > a[0].w - 128) cx = a[0].w - 128;
        af.ls.x = cx - 128;
        af.ls.y = cy < a[0].h ? cy : a[0].h - 1;
    }
    af.ls.depth16 = 1;
    double g[3];
    ae_gain(film, g);
    for (int c = 0; c < 3; c++) af.ls.exp[c] = af.ls.cap[c] = g[c];
    af.ls.exp[3] = af.ls.cap[3] = 1.0;

    if (s->carriage_out) {
        if (!avl_paper_feed(s)) return fail(s);
        s->carriage_out = 0;
    }

    /* FocusAE [0x1026a0]: factor = min(7.0, (128.0 * 65535.0 / 255.0) / max16) */
    if (cb) cb(ud, "focus exposure", -1);
    int r = DSE5400_OK;
    if (!pre_focus_scan(s, &af, 0)) { r = fail(s); goto out; }
    uint32_t mx = 0;
    for (unsigned i = 0; i < 256 * 3; i++)
        if (af.line[i] > mx) mx = af.line[i];
    if (!mx) mx = 1;
    double f = (128.0 * 65535.0 / 255.0) / (double)mx;
    if (f > 7.0) f = 7.0;
    for (int c = 0; c < 3; c++) af.ls.exp[c] = af.ls.cap[c] = f * g[c];
    dse5400_logf(s, 2, "focus AE: max16 %u -> factor %.3f", mx, f);

    if (sp->af_mode != DSE5400_AF_CLASSIC) {
        int b = 0;
        if (!autofocus_fast(s, &af, a[0].w, gd_on, &b, cb, ud)) { r = fail(s); goto out; }
        if (best_out) *best_out = b;
        goto out;
    }

    const int16_t half = DSE5400_FOCUS_HALF;      /* 170 */
    const int16_t lo_lim = -DSE5400_FOCUS_HALF;   /* -170 */
    uint32_t m, bestm = 0;
    int16_t best = 0;
    /* Coarse backlash: +190 */
    if (!focus_scan(s, &af, (int16_t)(half + DSE5400_FOCUS_BACKLASH), 3, NULL)) { r = fail(s); goto out; }
    av_delay_ticks(6);
    /* Coarse sweep: +170 .. -170 step -10 (35 points, mscan = 3) */
    for (int i = lo_lim; i <= half; i += 10) {
        if (dse5400i_should_cancel(s)) { s->last_error = AVE_CANCELLED; r = DSE5400_ERR_CANCELLED; goto out; }
        int16_t pos = (int16_t)-i;
        if (!focus_scan(s, &af, pos, 3, &m)) { r = fail(s); goto out; }
        dse5400_logf(s, 3, "focus %4d: %u", pos, m);
        if (m > bestm) { bestm = m; best = pos; }
        if (cb) cb(ud, "autofocus (coarse)", (i - lo_lim) / (double)DSE5400_FOCUS_RANGE);
    }
    /* Fine window: best ± 25, shifted into [-170, +170] */
    int16_t lo = (int16_t)(best - 25), hi = (int16_t)(best + 25);
    if (lo < lo_lim) { hi = (int16_t)(hi + (lo_lim - lo)); lo = lo_lim; }
    if (hi > half)   { lo = (int16_t)(lo - (hi - half));   hi = half; }
    if (!focus_scan(s, &af, (int16_t)(hi + DSE5400_FOCUS_BACKLASH), 1, NULL)) { r = fail(s); goto out; }
    av_delay_ticks(6);
    /* Fine sweep: hi .. lo+1 step -1 (50 points, mscan = 3) */
    bestm = 0;
    for (int i = lo; i < hi; i += 1) {
        if (dse5400i_should_cancel(s)) { s->last_error = AVE_CANCELLED; r = DSE5400_ERR_CANCELLED; goto out; }
        int16_t pos = (int16_t)(hi + lo - i);
        if (!focus_scan(s, &af, pos, 3, &m)) { r = fail(s); goto out; }
        dse5400_logf(s, 3, "focus %4d: %u", pos, m);
        if (m > bestm) { bestm = m; best = pos; }
        if (cb) cb(ud, "autofocus (fine)", (i - lo) / (double)(hi - lo));
    }
    /* Grain Dissolver focal shift [0x102080..0x1020b0]: best -= 5 clamped >= -170 */
    if (gd_on) {
        best = (int16_t)(best + DSE5400_FOCUS_GD_SHIFT);
        if (best < lo_lim) best = lo_lim;
    }
    /* Final backlash move + final position (mscan = 3) */
    if (!focus_scan(s, &af, (int16_t)(best + DSE5400_FOCUS_BACKLASH), 3, NULL)) { r = fail(s); goto out; }
    av_delay_ticks(6);
    if (!focus_scan(s, &af, best, 3, NULL)) { r = fail(s); goto out; }
    if (dse5400i_should_cancel(s)) { s->last_error = AVE_CANCELLED; r = DSE5400_ERR_CANCELLED; goto out; }
    dse5400_logf(s, 1, "autofocus: best position %d (sharpness %u, gd %d)", best, bestm, gd_on);
    if (best_out) *best_out = best;
out:
    /* HomePosition */
    if (s->scanning) avl_stop_scan(s);
    avl_paper_feed(s);
    s->carriage_out = 0;
    return r;
}

/* --------------------------------------------------------------- scanning */

void dse5400_default_params(dse5400_scan_params *p)
{
    memset(p, 0, sizeof *p);
    p->film = DSE5400_FILM_POSITIVE_COLOR;
    p->dpi = DSE5400_OPTICAL_DPI;
    p->bits = 16;
    p->exposure_ir = 1.0;
    p->focus = DSE5400_FOCUS_AUTO;
    p->multi_sample = 1;
    p->gd_mode = DSE5400_GD_AUTO;
    p->ir_mode = DSE5400_IR_OFF;
}

void dse5400_image_free(dse5400_image *img)
{
    if (!img) return;
    free(img->data);
    free(img->ir);
    free(img->ir_mask);
    memset(img, 0, sizeof *img);
}

uint8_t *dse5400_resample16(const uint16_t *src, int sw, int sh, int ch, int dw, int dh)
{
    uint16_t *dst = malloc((size_t)dw * (size_t)dh * (size_t)ch * 2);
    if (!dst) return NULL;
    const double fx = (double)sw / dw, fy = (double)sh / dh;
    for (int y = 0; y < dh; y++) {
        int y0 = (int)(y * fy), y1 = (int)((y + 1) * fy);
        if (y1 <= y0) y1 = y0 + 1;
        if (y1 > sh) y1 = sh;
        for (int x = 0; x < dw; x++) {
            int x0 = (int)(x * fx), x1 = (int)((x + 1) * fx);
            if (x1 <= x0) x1 = x0 + 1;
            if (x1 > sw) x1 = sw;
            for (int c = 0; c < ch; c++) {
                uint64_t sum = 0;
                for (int yy = y0; yy < y1; yy++)
                    for (int xx = x0; xx < x1; xx++)
                        sum += src[((size_t)yy * (size_t)sw + (size_t)xx) * (size_t)ch + (size_t)c];
                dst[((size_t)y * (size_t)dw + (size_t)x) * (size_t)ch + (size_t)c] =
                    (uint16_t)(sum / ((uint64_t)(y1 - y0) * (uint64_t)(x1 - x0)));
            }
        }
    }
    return (uint8_t *)dst;
}

static uint8_t *resample_f(const float *src, int sw, int sh, int ch, int dw, int dh)
{
    float *dst = malloc((size_t)dw * (size_t)dh * (size_t)ch * sizeof *dst);
    if (!dst) return NULL;
    const double fx = (double)sw / dw, fy = (double)sh / dh;
    for (int y = 0; y < dh; y++) {
        int y0 = (int)(y * fy), y1 = (int)((y + 1) * fy);
        if (y1 <= y0) y1 = y0 + 1;
        if (y1 > sh) y1 = sh;
        for (int x = 0; x < dw; x++) {
            int x0 = (int)(x * fx), x1 = (int)((x + 1) * fx);
            if (x1 <= x0) x1 = x0 + 1;
            if (x1 > sw) x1 = sw;
            for (int c = 0; c < ch; c++) {
                double sum = 0;
                for (int yy = y0; yy < y1; yy++)
                    for (int xx = x0; xx < x1; xx++)
                        sum += src[((size_t)yy * (size_t)sw + (size_t)xx) * (size_t)ch + (size_t)c];
                dst[((size_t)y * (size_t)dw + (size_t)x) * (size_t)ch + (size_t)c] =
                    (float)(sum / ((double)(y1 - y0) * (double)(x1 - x0)));
            }
        }
    }
    return (uint8_t *)dst;
}

int dse5400_scan(dse5400 *s, const dse5400_scan_params *sp, dse5400_image *img,
                 dse5400_progress_fn cb, void *ud)
{
    memset(img, 0, sizeof *img);
    if (!sp->float_out && sp->bits != 8 && sp->bits != 16) return DSE5400_ERR_PARAM;
    const int fl = sp->float_out != 0;
    const int film = film_type_code(sp->film);
    const int gray = !is_color(film);
    line_setting ls;
    memset(&ls, 0, sizeof ls);
    ls.mode = sp->preview ? MODE_PREVIEW : MODE_FINAL;
    ls.film = film;
    ls.frame = (uint16_t)(sp->frame > 0 ? sp->frame : 1);
    ls.gray = gray;
    ls.depth16 = 1;
    ls.samples = (uint8_t)(sp->multi_sample > 0 ? sp->multi_sample : 1);
    if (ls.samples != 1 && ls.samples != 2 && ls.samples != 4 && ls.samples != 8)
        return DSE5400_ERR_PARAM;

    dse5400_holder_info hi;
    int r = dse5400_get_holder(s, &hi);
    if (r) return r;
    r = film_format_check(s, &ls);
    if (r) return r;

    if (sp->frame > 0) {
        if (cb) cb(ud, "moving to frame", -1);
        r = dse5400_select_frame(s, sp->frame);
        if (r) return r;
    }

    ability_area a[4];
    image_ability(a);
    int want_ir = (!gray && !sp->preview && (sp->ir_mode != DSE5400_IR_OFF || sp->ir_capture_only));
    int out_dpi = sp->preview ? (sp->dpi > 0 && sp->dpi < a[1].dpi ? sp->dpi : a[1].dpi) : sp->dpi;
    if (out_dpi < 50 || out_dpi > DSE5400_OPTICAL_DPI) return DSE5400_ERR_PARAM;
    int scan_dpi;
    if (sp->preview) {
        scan_dpi = (out_dpi <= 168) ? 168 : (out_dpi <= 337) ? 337 : a[1].dpi;
    } else if (want_ir) {
        /* FS-V4 IR native steps: 2700 or 5400 dpi */
        scan_dpi = (out_dpi <= 2700) ? 2700 : DSE5400_OPTICAL_DPI;
    } else {
        scan_dpi = (out_dpi <= 675)  ? 675
                 : (out_dpi <= 1350) ? 1350
                 : (out_dpi <= 2700) ? 2700
                                     : DSE5400_OPTICAL_DPI;
    }
    const double k = (double)scan_dpi / out_dpi;

    uint32_t fw = (uint32_t)((uint64_t)a[0].w * (uint64_t)scan_dpi / DSE5400_OPTICAL_DPI);
    uint32_t fh = (uint32_t)((uint64_t)a[0].h * (uint64_t)scan_dpi / DSE5400_OPTICAL_DPI);
    uint32_t x = 0, y = 0, w = fw, h = fh;
    int crop = !sp->preview && sp->w > 0 && sp->h > 0;
    uint32_t want_x = 0, want_w = 0, want_h = 0;
    if (crop) {
        if (sp->x < 0 || sp->y < 0) return DSE5400_ERR_PARAM;
        double fx = sp->x * k, fy = sp->y * k, fwd = sp->w * k, fhd = sp->h * k;
        if (fx + fwd > fw + 0.5 || fy + fhd > fh + 0.5) return DSE5400_ERR_PARAM;
        want_x = (uint32_t)fx;
        x = want_x;
        y = (uint32_t)fy;
        want_w = (uint32_t)ceil(fwd);
        want_h = (uint32_t)ceil(fhd);
        h = want_h;
        if (y + h > fh) h = fh - y;
        w = (want_w + 3u) & ~3u;
        if (w > fw) w = fw & ~3u;
        if ((uint64_t)x + w > fw) x = fw - w;
    } else {
        w &= ~3u;
    }
    if ((uint64_t)x + w > fw || (uint64_t)y + h > fh || w < 4 || h < 1) return DSE5400_ERR_PARAM;
    ls.x = x; ls.y = y; ls.w = w; ls.h = h;
    ls.dpi = (uint16_t)scan_dpi;
    ls.ir_on = want_ir;
    ls.gd_on = dse5400_gd_effective(sp);

    double stdg[3];
    dse5400_film_default_exposure(sp->film, stdg);
    for (int c = 0; c < 3; c++) {
        ls.cap[c] = stdg[c];
        ls.exp[c] = sp->exposure[c] > 0 ? sp->exposure[c] : stdg[c];
    }
    ls.exp[3] = sp->exposure_ir > 0 ? sp->exposure_ir : 1.0;
    ls.cap[3] = 1.0;
    ls.unlimited = sp->unlimited_exposure != 0;

    int focus = sp->focus;
    int keep_focus = (sp->manual_focus_keep || focus == DSE5400_FOCUS_KEEP);
    if (keep_focus) {
        ls.manual_focus_keep = 1;
        focus = s->last_focus;
    } else if (focus == DSE5400_FOCUS_AUTO) {
        int best = 0;
        r = dse5400_autofocus(s, sp, &best, cb, ud);
        if (r) return r;
        focus = best;
    }
    if (focus < -DSE5400_FOCUS_HW_LIMIT || focus > DSE5400_FOCUS_HW_LIMIT) return DSE5400_ERR_PARAM;
    ls.focus = (int16_t)focus;

    if (cb) cb(ud, "preparing", -1);
    if (!scan_calibration_check(s)) return fail(s);
    if (!update_setup_data(s)) return fail(s);
    double dg[3], would[3];
    check_gain_limit(s, &ls, dg);
    memcpy(would, dg, sizeof would);
    if (sp->raw) dg[0] = dg[1] = dg[2] = 1.0;
    dse5400_logf(s, 2, "exposure %.3f/%.3f/%.3f ir %.3f dg %.3f/%.3f/%.3f focus %d%s gd %d ir_on %d",
                 ls.exp[0], ls.exp[1], ls.exp[2], ls.exp[3],
                 dg[0], dg[1], dg[2], focus, keep_focus ? " (keep)" : "", ls.gd_on, ls.ir_on);

    if (ls.mode == MODE_FINAL) {
        if (s->carriage_out) {
            if (!avl_paper_feed(s) && s->last_error && s->last_error != 0xa2) return fail(s);
            s->carriage_out = 0;
        }
        if (!is_posi_std_exp(ls.exp)) {
            double de[3] = { ls.exp[0], ls.exp[1], ls.exp[2] };
            if (gray) { de[0] = 1.0; de[1] = ls.exp[0]; de[2] = 1.0; }
            if (cb) cb(ud, "dark calibration", -1);
            if (!avl_dark_calibration(s, de, ls.gd_on ? 1 : 0)) return fail(s);
        }
    }

    const int ch = gray ? 1 : 3;
    const int need_ir_clean = (want_ir && sp->ir_mode != DSE5400_IR_OFF && !sp->ir_capture_only && !gray);
    const int scan_float = fl && !need_ir_clean; /* clean IR in 16-bit before float conversion */
    const size_t ssz = scan_float ? sizeof(float) : 2u;
    const size_t stride = (size_t)w * (size_t)ch * ssz;
    const uint32_t yr = (s->probe_yres && scan_dpi == DSE5400_OPTICAL_DPI) ? s->probe_yres : DSE5400_OPTICAL_DPI;
    const uint32_t hs = (uint32_t)((uint64_t)h * (uint64_t)yr / DSE5400_OPTICAL_DPI);
    uint8_t *buf = malloc(stride * (size_t)hs);
    uint16_t *ir_buf = want_ir ? malloc((size_t)w * (size_t)hs * sizeof *ir_buf) : NULL;
    if (!buf || (want_ir && !ir_buf)) {
        free(buf);
        free(ir_buf);
        return DSE5400_ERR_NOMEM;
    }

    progress pg = { cb, ud, sp->preview ? "preview" : "scanning" };
    int scanned = line_scan(s, &ls, scan_float ? NULL : buf, ir_buf, scan_float ? (float *)buf : NULL,
                            stride, hs, dg, &pg);
    h = hs;
    int err = s->last_error;
    if (cb) cb(ud, "returning carriage", -1);
    if (avl_paper_feed(s)) s->carriage_out = 0;
    if (!scanned) {
        free(buf);
        free(ir_buf);
        s->last_error = err;
        return fail(s);
    }

    /* Run open-source IR dust/scratch cleaning before resampling/crop so
     * registration operates at full native scanner pixel grid. */
    uint8_t *mask_buf = NULL;
    int silver_det = 0;
    dse5400_ir_reg_stats ir_stats;
    memset(&ir_stats, 0, sizeof ir_stats);
    if (need_ir_clean && ir_buf) {
        if (cb) cb(ud, "cleaning dust & scratches (IR)", -1);
        mask_buf = calloc((size_t)w * (size_t)h, 1);
        char ir_err[256] = { 0 };
        int cr = dse5400_ir_clean_inplace((uint16_t *)buf, ir_buf, (int)w, (int)h,
                                          sp->ir_mode, !sp->no_silver_guard,
                                          mask_buf, &silver_det, &ir_stats, ir_err, sizeof ir_err);
        if (cr != DSE5400_OK) {
            dse5400_logf(s, 1, "IR cleaning failed: %s", ir_err[0] ? ir_err : dse5400_strerror(cr));
            free(mask_buf);
            mask_buf = NULL;
        } else {
            img->ir_cleaned = !silver_det;
            img->ir_silver_detected = silver_det;
            img->ir_stats = ir_stats;
        }
    }

    /* If caller asked for float_out AND IR clean ran in 16-bit, promote now */
    if (fl && !scan_float) {
        size_t n_samp = (size_t)w * (size_t)h * (size_t)ch;
        float *fb = malloc(n_samp * sizeof *fb);
        if (!fb) { free(buf); free(ir_buf); free(mask_buf); return DSE5400_ERR_NOMEM; }
        const uint16_t *u = (const uint16_t *)buf;
        for (size_t i = 0; i < n_samp; i++) fb[i] = u[i] / 65535.0f;
        free(buf);
        buf = (uint8_t *)fb;
    }

    const size_t out_ssz = fl ? sizeof(float) : 2u;
    img->channels = ch;
    img->bits = fl ? 32 : 16;
    img->focus = focus;
    img->gd_used = ls.gd_on;
    for (int c = 0; c < 3; c++) {
        img->digital_gain[c] = dg[c];
        img->raw_gain[c] = would[gray ? 0 : c];
    }

    if (k != 1.0) {
        int dw = (int)(w / k), dh = (int)(h / k);
        if (dw < 1) dw = 1;
        if (dh < 1) dh = 1;
        uint8_t *rs = fl ? resample_f((float *)buf, (int)w, (int)h, ch, dw, dh)
                         : dse5400_resample16((uint16_t *)buf, (int)w, (int)h, ch, dw, dh);
        free(buf);
        if (!rs) { free(ir_buf); free(mask_buf); return DSE5400_ERR_NOMEM; }
        buf = rs;
        if (ir_buf && sp->ir_keep_raw) {
            uint8_t *irs = dse5400_resample16(ir_buf, (int)w, (int)h, 1, dw, dh);
            free(ir_buf);
            ir_buf = (uint16_t *)irs;
        }
        if (mask_buf) {
            free(mask_buf);
            mask_buf = NULL;
        }
        w = (uint32_t)dw;
        h = (uint32_t)dh;
    }

    if (crop) {
        const size_t bpp = (size_t)ch * out_ssz;
        uint32_t ox = (uint32_t)((want_x - x) / k + 0.5);
        uint32_t ow = (uint32_t)sp->w;
        uint32_t oh = (uint32_t)((uint64_t)sp->h * (uint64_t)yr / DSE5400_OPTICAL_DPI);
        if (ox > w) ox = w;
        if (ow > w - ox) ow = w - ox;
        if (oh > h) oh = h;
        if (ow != w || oh != h) {
            for (uint32_t yy = 0; yy < oh; yy++)
                memmove(buf + (size_t)yy * (size_t)ow * bpp,
                        buf + ((size_t)yy * (size_t)w + (size_t)ox) * bpp,
                        (size_t)ow * bpp);
            if (ir_buf && sp->ir_keep_raw) {
                for (uint32_t yy = 0; yy < oh; yy++)
                    memmove(ir_buf + (size_t)yy * (size_t)ow,
                            ir_buf + (size_t)yy * (size_t)w + (size_t)ox,
                            (size_t)ow * sizeof *ir_buf);
            }
            if (mask_buf) {
                for (uint32_t yy = 0; yy < oh; yy++)
                    memmove(mask_buf + (size_t)yy * (size_t)ow,
                            mask_buf + (size_t)yy * (size_t)w + (size_t)ox,
                            (size_t)ow);
            }
            w = ow;
            h = oh;
        }
    }

    img->width = (int)w;
    img->height = (int)h;
    img->dpi = out_dpi;
    img->stride = (size_t)w * (size_t)ch * out_ssz;
    img->data = buf;
    if (sp->ir_keep_raw && ir_buf) {
        img->ir = ir_buf;
    } else {
        free(ir_buf); /* Audit Fix #6: free IR scratch promptly */
        img->ir = NULL;
    }
    img->ir_mask = mask_buf;

    if (!fl && sp->bits == 8) {
        uint16_t *s16 = (uint16_t *)buf;
        size_t n = (size_t)w * (size_t)h * (size_t)ch;
        for (size_t i = 0; i < n; i++) buf[i] = (uint8_t)(s16[i] >> 8);
        img->bits = 8;
        img->stride = (size_t)w * (size_t)ch;
    }
    return DSE5400_OK;
}
