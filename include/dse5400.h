/*
 * libdse5400 - user-space driver for the Minolta DiMAGE Scan Elite 5400
 * (Mark I, Model 2890, USB 0686:400e, firmware product id "FS-V4").
 *
 * Reimplemented from the PowerPC Mac driver (DS116E: MFSBaseLib, MFSLib,
 * MFSIFLib, MFSIOUsb, MFSButton Monitor).
 */
#ifndef DSE5400_H
#define DSE5400_H

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct dse5400 dse5400;
typedef struct dse5400_transport dse5400_transport;

typedef void (*dse5400_log_fn)(void *ud, int level, const char *msg);
/* progress: stage text and fraction 0..1 (negative when unknown) */
typedef void (*dse5400_progress_fn)(void *ud, const char *stage, double fraction);
/* cancel callback: return non-zero to abort the active operation cleanly */
typedef int  (*dse5400_cancel_fn)(void *ud);

/* Verified Elite 5400 (CBaseMethod2890 / FS-V4) geometry & focus constants */
#define DSE5400_OPTICAL_DPI     5400
#define DSE5400_MAX_PIXELS      5232
#define DSE5400_MAX_LINES       7800
#define DSE5400_PREVIEW_DPI      675
#define DSE5400_PREVIEW_PIXELS   654
#define DSE5400_PREVIEW_LINES    975
#define DSE5400_INDEX_DPI        168
#define DSE5400_INDEX_PIXELS     163
#define DSE5400_INDEX_LINES      243
#define DSE5400_DOUBLE_CLOCK_DPI 1350

#define DSE5400_AF_FAST          0
#define DSE5400_AF_CLASSIC       1

/* Focus sentinels and verified CBaseMethod2890 / MFSLib bounds */
#define DSE5400_FOCUS_AUTO       0x7fff
#define DSE5400_FOCUS_KEEP      (-0x8000)
#define DSE5400_FOCUS_RANGE      340   /* CBaseMethod2890::GetScannerExtInfo +0x48 = 0x154 */
#define DSE5400_FOCUS_HALF       170   /* AF sweep [-170, +170] */
#define DSE5400_FOCUS_HW_LIMIT   190   /* V4 GetScannerSpecificInfo +0x00 = 0x00be */
#define DSE5400_FOCUS_BACKLASH   20
#define DSE5400_FOCUS_GD_SHIFT  (-5)   /* IsDiffuserOn shift applied by MFSLib::AutoFocus */
#define DSE5400_FOCUS_NUDGE_MAX  20    /* safe clamped step for probe --stage 2 */

enum dse5400_status {
    DSE5400_OK = 0,
    DSE5400_ERR_IO = -1,           /* USB transport failure */
    DSE5400_ERR_SCANNER = -2,      /* scanner reported an error, see dse5400_last_error() */
    DSE5400_ERR_PARAM = -3,
    DSE5400_ERR_NOMEM = -4,
    DSE5400_ERR_NO_HOLDER = -5,
    DSE5400_ERR_WRONG_HOLDER = -6,
    DSE5400_ERR_NO_FRAME = -7,
    DSE5400_ERR_CANCELLED = -8,
    DSE5400_ERR_FIRMWARE = -9,
    DSE5400_ERR_BUSY = -10,        /* USB lock held by another process (EWOULDBLOCK) */
};

typedef enum {
    DSE5400_HOLDER_NONE = 0,       /* nothing inserted */
    DSE5400_HOLDER_STRIP,          /* FH-M10 35 mm film strip holder (6 frames) */
    DSE5400_HOLDER_SLIDE,          /* FH-S10 35 mm mounted slide holder (4 slides) */
    DSE5400_HOLDER_UNKNOWN,
} dse5400_holder;

typedef enum {
    DSE5400_FILM_POSITIVE_COLOR = 0,
    DSE5400_FILM_NEGATIVE_COLOR,
    DSE5400_FILM_POSITIVE_BW,
    DSE5400_FILM_NEGATIVE_BW,
} dse5400_film;

/* Grain Dissolver control: AUTO mirrors MFSLib::IsDiffuserOn (ON with color IR >= 64x64) */
typedef enum {
    DSE5400_GD_AUTO = 0,
    DSE5400_GD_OFF  = 1,
    DSE5400_GD_ON   = 2,
} dse5400_gd_mode;

/* Infrared dust/scratch cleaning strength */
typedef enum {
    DSE5400_IR_OFF    = 0,
    DSE5400_IR_NORMAL = 1,
    DSE5400_IR_STRONG = 2,
} dse5400_ir_mode;

/* Negative processing mode (default: original Minolta processing with MLTF5400n.icc) */
typedef enum {
    DSE5400_NEG_MINOLTA = 0,
    DSE5400_NEG_RAW     = 1,
} dse5400_neg_mode;

typedef struct {
    int tiles_x, tiles_y, valid_tiles;
    float mean_dx, mean_dy;
    float min_dx, max_dx;
    float min_dy, max_dy;
    float var_dx, var_dy;
} dse5400_ir_reg_stats;

typedef struct {
    char vendor[9];
    char product[17];
    char revision[5];
    int optical_dpi;               /* 5400 */
    int max_pixels;                /* 5232 at optical resolution, 35 mm */
    int max_lines;                 /* 7800 */
    int firmware_needs_update;
    uint8_t inquiry[96];
} dse5400_info;

typedef struct {
    dse5400_holder holder;
    int raw_type;                  /* READ 0x87 byte 0 */
    int frames;                    /* number of frame positions (6 strip, 4 slide) */
    int current_frame;             /* READ 0x87 byte 1 */
} dse5400_holder_info;

typedef struct {
    dse5400_film film;
    int dpi;                       /* output resolution, 50..5400 */
    int bits;                      /* 8 or 16 per channel */
    int frame;                     /* 1..N; 0 keeps the current position */
    /* area in pixels at 'dpi', relative to the frame; w/h 0 = whole frame */
    int x, y, w, h;
    double exposure[3];            /* per-channel exposure factors; 0 = film default */
    double exposure_ir;            /* IR exposure factor; 0 = 1.0 */
    int focus;                     /* focus motor position; DSE5400_FOCUS_AUTO or DSE5400_FOCUS_KEEP */
    int preview;                   /* 1: fast 675 dpi preview of the whole frame */
    int multi_sample;              /* 1 (default), 2, 4 or 8 */
    int raw;                       /* 1: no host-side digital gain */
    int af_mode;                   /* DSE5400_AF_FAST (default) or DSE5400_AF_CLASSIC */
    int float_out;                 /* 1: 32-bit float samples (image bits = 32), keeping
                                      the full precision of multi-sampling */
    int unlimited_exposure;        /* 1: allow exposures above the original software's
                                      cap, up to the hardware maximum (HDR) */
    dse5400_ir_mode ir_mode;       /* OFF (default), NORMAL, STRONG (captures 4th IR ch) */
    int ir_capture_only;           /* 1: capture 4th IR ch without running IR cleaning */
    int ir_keep_raw;               /* 1: keep raw 16-bit IR plane in img->ir */
    int no_silver_guard;           /* 1: disable silver B&W auto-guard during IR clean */
    dse5400_gd_mode gd_mode;       /* AUTO (default), OFF, ON */
    int manual_focus_keep;         /* 1: send focus = -0x8000 / desc[62] |= 0x02 */
} dse5400_scan_params;

typedef struct {
    int width, height;             /* pixels */
    int channels;                  /* 3 (RGB), 1 (gray), or 4 (RGBI) */
    int bits;                      /* 8, 16, or 32 (float, 1.0 = full scale) */
    int dpi;
    size_t stride;                 /* bytes per line */
    uint8_t *data;                 /* 16 bit and float samples are host-endian */
    uint16_t *ir;                  /* optional 16-bit IR plane (width * height), or NULL */
    uint8_t *ir_mask;              /* optional 8-bit defect mask (width * height), or NULL */
    int ir_cleaned;                /* 1: IR dust/scratch cleaning was applied */
    int ir_silver_detected;        /* 1: silver B&W auto-guard skipped IR cleaning */
    dse5400_ir_reg_stats ir_stats; /* IR<->RGB tiled registration summary */
    int gd_used;                   /* 1: Grain Dissolver was enabled for this scan */
    double digital_gain[3];        /* host gain applied */
    int focus;                     /* focus position used */
    double raw_gain[3];            /* raw scans: the gain normal output would have
                                      applied (white balance for raw converters) */
    int inverted;                  /* 1: a negative turned positive by
                                      dse5400_invert_negative (no longer scanner colour) */
    int minolta;                   /* 1: Minolta-processed positive (film curves applied;
                                      colour in MLTF5400n "Nega Input" encoding, gray
                                      gamma 2.2) */
} dse5400_image;

/* lifecycle */
int  dse5400_open_usb(dse5400 **out, char *err, size_t errlen);
int  dse5400_open_usb_nb(dse5400 **out, char *err, size_t errlen);
int  dse5400_open_ex(const char *path, int nonblock, dse5400 **out, char *err, size_t errlen);
int  dse5400_open_transport(dse5400 **out, dse5400_transport *t);
void dse5400_close(dse5400 *s);
void dse5400_set_log(dse5400 *s, dse5400_log_fn fn, void *ud, int verbose);
void dse5400_set_firmware_path(dse5400 *s, const char *path);
void dse5400_set_cancel_cb(dse5400 *s, dse5400_cancel_fn cb, void *ud);
void dse5400_request_cancel(dse5400 *s);
void dse5400_clear_cancel(dse5400 *s);
int  dse5400_last_error(dse5400 *s);
const char *dse5400_strerror(int status);
const char *dse5400_scanner_error_text(int code);

/* queries */
int  dse5400_get_info(dse5400 *s, dse5400_info *info);
int  dse5400_get_holder(dse5400 *s, dse5400_holder_info *h);
/* Quick Scan button: READ 0xA1 (8 B) + SEND 0xA1 latch clear if set */
int  dse5400_read_button(dse5400 *s, int *pressed);

/* bring-up: opt-in firmware check, lamp warm-up and DoSetupV4 2x3 shading
 * calibration (MFSBaseLibInit / InitializeBaseScanner / DoSetupV4). */
int  dse5400_initialize(dse5400 *s, int allow_firmware_update, dse5400_progress_fn cb, void *ud);

/* mechanics */
int  dse5400_select_frame(dse5400 *s, int frame);
int  dse5400_eject(dse5400 *s);
int  dse5400_home(dse5400 *s);
/* SEND 0x92 (reset to initial state), then wait up to 'seconds' until the
 * scanner answers TEST UNIT READY. Clears calibration state in this session. */
int  dse5400_reset(dse5400 *s, int seconds);
int  dse5400_set_focus(dse5400 *s, int position);
/* Clamped relative focus move (+/-DSE5400_FOCUS_NUDGE_MAX, target in [-170,170]). */
int  dse5400_focus_nudge(dse5400 *s, int delta, int *new_pos);
int  dse5400_autofocus(dse5400 *s, const dse5400_scan_params *p, int *best, dse5400_progress_fn cb, void *ud);
int  dse5400_gd_effective(const dse5400_scan_params *p);

/* scanning */
void dse5400_default_params(dse5400_scan_params *p);
void dse5400_film_default_exposure(dse5400_film film, double exp[3]);
int  dse5400_scan(dse5400 *s, const dse5400_scan_params *p, dse5400_image *img, dse5400_progress_fn cb, void *ud);
void dse5400_image_free(dse5400_image *img);

/* Negatives with the original Minolta software's processing: autofocus, an
 * auto-exposure prescan (675 dpi) analysed by the original AE algorithm, a
 * final scan at the AE exposure and the original film curves (inversion,
 * orange mask / base removal).  The result is a positive 16-bit (or 8-bit)
 * image in the colour space described by Minolta's MLTF5400n.icc. */
typedef struct {
    double exposure[3];            /* exposure factors chosen by auto-exposure */
    int focus;
    int black_level[3];            /* film base / black levels found (10 bit) */
} dse5400_minolta_info;
int  dse5400_scan_minolta(dse5400 *s, const dse5400_scan_params *p, dse5400_image *img, dse5400_minolta_info *info,
                          dse5400_progress_fn cb, void *ud);

/* Preview of a negative with Minolta processing from a single 675 dpi scan
 * (also cached as the AE prescan for the frame). */
int  dse5400_preview_minolta(dse5400 *s, const dse5400_scan_params *p, dse5400_image *img, dse5400_minolta_info *info,
                             dse5400_progress_fn cb, void *ud);

/* HDR: raw float scan at requested exposure plus a second pass 'ev' stops
 * brighter (capped by hardware), aligned and merged in linear light. */
typedef struct {
    double ev;                     /* exposure difference actually achieved */
    double ratio[3];               /* measured long/short ratio per channel */
    double shift;                  /* vertical offset of the second pass, lines */
} dse5400_hdr_info;
int  dse5400_scan_hdr(dse5400 *s, const dse5400_scan_params *p, double ev, dse5400_image *img, dse5400_hdr_info *info,
                      dse5400_progress_fn cb, void *ud);

/* dse5400_scan_minolta with an HDR final scan (ev > 0; ev = 0: normal one). */
int  dse5400_scan_minolta_hdr(dse5400 *s, const dse5400_scan_params *p, double ev, dse5400_image *img,
                              dse5400_minolta_info *info, dse5400_hdr_info *hdr, dse5400_progress_fn cb, void *ud);

/* Scanner MTF profile (0..1 cycles/pixel in DSE5400_MTF_BINS steps). */
#define DSE5400_MTF_BINS 65
typedef struct {
    int valid;
    int dpi;                       /* scan resolution measured at */
    double mtf[2][3][DSE5400_MTF_BINS];
    double mtf50[2];               /* cycles/pixel where the MTF is 0.5 (green) */
    double nyquist[2];             /* MTF at 0.5 cycles/pixel */
    double sigma[2];               /* gaussian with the same MTF, pixels */
    int measured[2];               /* 0: copied from the other direction */
    int samples;                   /* multi-sampling it was measured with */
    int focus;                     /* focus position it was measured at */
} dse5400_mtf_profile;
int  dse5400_measure_edge_mtf(const dse5400_image *img, dse5400_mtf_profile *pr, FILE *report);
int  dse5400_mtf_write(const dse5400_mtf_profile *pr, const char *path);
int  dse5400_mtf_read(const char *path, dse5400_mtf_profile *pr);
/* Returns 0 / uncalibrated at 5400 dpi until measured on real Elite 5400 hardware. */
int  dse5400_mtf_default(int multi, dse5400_mtf_profile *pr);
void dse5400_mtf_merge(dse5400_mtf_profile *pr, const dse5400_mtf_profile *old);
int  dse5400_find_edge(const dse5400_image *img, int t, double *x, double *y, int *len);

/* Sensor noise profile */
#define DSE5400_NOISE_LEVELS 6
#define DSE5400_NPS_BINS 17        /* 0 .. 0.5 cycles/pixel */
typedef struct {
    int valid, levels;
    double mean[3][DSE5400_NOISE_LEVELS];
    double var[3][DSE5400_NOISE_LEVELS];
    double shape_x[DSE5400_NPS_BINS], shape_y[DSE5400_NPS_BINS];
} dse5400_noise_profile;
double dse5400_noise_var(const dse5400_noise_profile *np, int c, double signal);
int  dse5400_noise_write(const dse5400_noise_profile *np, const char *path);
int  dse5400_noise_read(const char *path, dse5400_noise_profile *np);
int  dse5400_noise_default(dse5400_noise_profile *np);

/* Calibration scans (research) */
int  dse5400_research_mtf(dse5400 *s, const dse5400_scan_params *p, const char *outdir, dse5400_mtf_profile pr[2],
                          FILE *report, dse5400_progress_fn cb, void *ud);
int  dse5400_research_grain(dse5400 *s, const dse5400_scan_params *p, const char *outdir, const dse5400_noise_profile *np,
                            dse5400_mtf_profile pr[2], FILE *report, dse5400_progress_fn cb, void *ud);
int  dse5400_research_noise(dse5400 *s, const dse5400_scan_params *p, const char *outdir, dse5400_noise_profile *np,
                            FILE *report, dse5400_progress_fn cb, void *ud);

/* Experimental enhance: MTF compensation, denoise, resample */
#define DSE5400_DENOISE_OFF  0
#define DSE5400_DENOISE_LOW  1
#define DSE5400_DENOISE_HIGH 2
typedef struct {
    int sharpen;
    int denoise;
    int target_dpi;
    const dse5400_mtf_profile *mtf;
    const dse5400_noise_profile *noise;
    int samples;
    int hdr;
    double strength;
} dse5400_enhance_params;
typedef struct {
    int sharpened, resampled;
    double gain_max;
    double sensor_sigma, grain_sigma;
    double flat_share;
} dse5400_enhance_info;
int  dse5400_enhance(dse5400_image *img, const dse5400_enhance_params *ep, dse5400_enhance_info *info);
void dse5400_set_enhance(dse5400 *s, const dse5400_enhance_params *ep);
void dse5400_enhance_result(const dse5400 *s, dse5400_enhance_info *info);

/* Deblur */
#define DSE5400_DEBLUR_OFF  0
#define DSE5400_DEBLUR_LOW  1
#define DSE5400_DEBLUR_HIGH 2
#define DSE5400_TONE_LINEAR   0
#define DSE5400_TONE_GAMMA22  1
#define DSE5400_TONE_NEGATIVE 2
typedef struct {
    double sigma;
    double sigma_min, sigma_max;
    int tiles, measured;
    int applied;
} dse5400_deblur_info;
int  dse5400_deblur(dse5400_image *img, int level, int tone, dse5400_deblur_info *info);
int  dse5400_deblur_dng(const char *in, const char *out, int level, int tone, dse5400_deblur_info *info);

/* Linear DNG output using MLTF5400p.icc matrix (or built-in 5400 fallback) */
int  dse5400_write_dng(const dse5400_image *img, const char *path, int float_bits, const void *icc, size_t icc_len);

/* Diagnostics ("dse5400 research") */
int  dse5400_research(dse5400 *s, const dse5400_scan_params *p, const char *which, const char *outdir, FILE *report,
                      dse5400_progress_fn cb, void *ud);

/* Offline Minolta conversion (reads darkAvgofNormal.bin / whiteAvgofNormal.bin) */
int  dse5400_minolta_convert(const dse5400_image *in, dse5400_film film, const double in_exposure[3],
                             dse5400_image *out, dse5400_minolta_info *info);

/* Streaming / multi-strip TIFF I/O (supports 1-ch gray, 3-ch RGB, 4-ch RGBI) */
int  dse5400_read_tiff(const char *path, dse5400_image *img);
int  dse5400_read_tiff_rgbi(const char *path, dse5400_image *rgb, uint16_t **ir_out);
int  dse5400_write_tiff(const dse5400_image *img, const char *path);
int  dse5400_write_tiff_icc(const dse5400_image *img, const char *path, const void *icc, size_t icc_len);
int  dse5400_write_tiff_rgbi(const dse5400_image *rgb, const uint16_t *ir, const char *path,
                             const void *icc, size_t icc_len);

/* Path inside ~/Library/Application Support/dse5400 (DSE5400_SUPPORT_DIR overrides) */
int  dse5400_support_path(const char *name, char *out, size_t n);

/* Read a DNG written by dse5400_write_dng (samples as stored: linear) */
int  dse5400_read_dng(const char *path, dse5400_image *img);

/* Simple post-processing helpers for raw scans */
void dse5400_invert_negative(dse5400_image *img, int auto_levels);
void dse5400_to_display(dse5400_image *img);

#ifdef __cplusplus
}
#endif
#endif
