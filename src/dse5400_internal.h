/*
 * Internal state of the Minolta DiMAGE Scan Elite 5400 (FS-V4) driver.
 *
 * The scanner-control logic is a reimplementation of the "AVI" layer that is
 * statically linked into DS116E's MFSBaseLib (CBaseMethod2890, product_type
 * 11 / 0x0b).  Comments of the form [0x13xxxx] refer to addresses in the
 * PowerPC MFSBaseLib disassembly; see docs/PROTOCOL.md.
 */
#ifndef DSE5400_INTERNAL_H
#define DSE5400_INTERNAL_H

#include "dse5400.h"
#include "transport.h"
#include <stdint.h>
#include <stdio.h>

/* ---- byte order helpers: the scanner mixes big- and little-endian fields */
static inline uint16_t be16(const uint8_t *p) { return (uint16_t)((uint16_t)p[0] << 8 | p[1]); }
static inline uint16_t le16(const uint8_t *p) { return (uint16_t)((uint16_t)p[1] << 8 | p[0]); }
static inline uint32_t be32(const uint8_t *p) { return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]; }
static inline void put_be16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
static inline void put_le16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static inline void put_be32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v; }
static inline void put_le32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }

/* ---- SCSI-style opcodes (CmdXxx in the AVI layer) */
enum {
    OP_TEST_UNIT_READY = 0x00,
    OP_REQUEST_SENSE   = 0x03,
    OP_INQUIRY         = 0x12,
    OP_RESERVE_UNIT    = 0x16,
    OP_RELEASE_UNIT    = 0x17,
    OP_SCAN            = 0x1b,
    OP_SET_WINDOW      = 0x24,
    OP_READ            = 0x28,
    OP_SEND            = 0x2a,
    OP_OBJECT_POSITION = 0x31,
};

/* ---- READ / SEND data type codes (FS-V4) */
enum {
    DT_IMAGE           = 0x00,
    DT_CALIB_FORMAT    = 0x60, /* READ 42 bytes (0x2a) on FS-V4 */
    DT_CALIB_GRAY      = 0x61, /* READ white shading data, gray */
    DT_CALIB_COLOR     = 0x62, /* READ white shading data, color (2x when cal_mode 2|3) */
    DT_CALIB_DARK      = 0x66, /* READ dark shading data (2x when cal_mode 2|3) */
    DT_NVM             = 0x69, /* READ 128 bytes */
    DT_ACCEL_TABLE     = 0x6c, /* READ 24 byte request / SEND table */
    DT_RAW_INFO        = 0x70, /* READ 42 bytes (0x2a) on FS-V4 */
    DT_RAW_LINE        = 0x71,
    DT_GAMMA           = 0x81, /* SEND 512 bytes, qualifier = channel */
    DT_SHADING         = 0x82, /* SEND, qualifier 0-2 white RGB, 3-5 dark RGB */
    DT_HOLDER          = 0x87, /* READ/SEND 8 bytes */
    DT_FOCUS           = 0x88, /* SEND 8 bytes (clamped [-190, +190]) */
    DT_FIRMWARE        = 0x90, /* READ 34 bytes status / SEND image ("FS-V4") */
    DT_DARK_CFG        = 0x91, /* SEND 8 bytes {gain_r,gain_g,gain_b,0,0,0,0,0} */
    DT_RESET           = 0x92, /* SEND 8 bytes */
    DT_LIGHT_STATUS    = 0xa0, /* READ 1 byte */
    DT_BUTTON          = 0xa1, /* READ 8 bytes / SEND 8 bytes latch clear */
};

/* ---- error codes kept in last_error (GetScannerStatusEx) */
enum {
    AVE_OK           = 0x00,
    AVE_LAMP         = 0x73,
    AVE_GENERIC      = 0x7b,
    AVE_NOMEM        = 0x7f,
    AVE_PARAM        = 0x97,
    AVE_ALLOC        = 0x98,
    AVE_SENSE_FAILED = 0x9a,
    AVE_NOT_SCANNING = 0x9f,
    AVE_BUSY         = 0xa2,
    AVE_FW_FILE      = 0xa6,
    AVE_FW_READ      = 0xfa,
    AVE_CANCELLED    = 0xfe, /* host-side cancellation sentinel */
};

#define PRODUCT_TYPE_ELITE5400 11    /* 0x0b: DS Elite5400 / FS-V4 */
#define CAL_FMT_LEN            42    /* 0x2a bytes on FS-V4 (READ 0x60 / 0x70) */
#define SHD_CH                 4     /* R, G, B, IR */
#define SHD_W                  5400  /* 0x1518 pixels per channel */
#define SHD_BANK_BYTES         (SHD_CH * SHD_W * 2) /* 0xa8c0 = 43,200 bytes */

/* The 0x63-byte FS-V4 scan parameter block passed to SetScanParameterV4.
 * Offsets match DS116E MFSBaseLib GetAVLibScanParameter [0x11009c] and
 * SetScanParameterEx [0x134f30]. */
typedef struct {
    uint16_t ulx, uly;          /* 0x00 0x02: origin (pixels at xres/yres) */
    uint16_t width, length;     /* 0x04 0x06: extent in base units or pixels */
    uint16_t pixels, lines;     /* 0x08 0x0a: requested pixels/lines */
    uint8_t  mode;              /* 0x0c: 0 lineart 1 halftone 2 gray 4 color */
    uint8_t  b0d;               /* 0x0d */
    uint8_t  bits;              /* 0x0e: bits per pixel (8,16,24,48) */
    uint8_t  b0f;               /* 0x0f */
    int8_t   contrast;          /* 0x10 */
    int8_t   brightness;        /* 0x11 */
    uint8_t  halftone;          /* 0x12 */
    uint8_t  highlight;         /* 0x13 */
    uint8_t  shadow;            /* 0x14 */
    uint8_t  gray_filter;       /* 0x15 */
    uint8_t  invert;            /* 0x16 */
    uint16_t flags;             /* 0x18 */
    uint16_t exp_r, exp_g, exp_b; /* 0x1a..0x1f: exposure in percent */
    uint16_t xres, yres;        /* 0x20 0x22 */
    int16_t  focus;             /* 0x2a */
    uint16_t multi_lines;       /* 0x2c */
    uint8_t  multi_scan;        /* 0x2e */
    uint8_t  multi_sample;      /* 0x2f */
    int32_t  is_aps;            /* 0x30 (0 on Elite 5400; 35mm only) */
    int32_t  film_flag;         /* 0x34: film type 6 or 10 */
    int32_t  focus_mode;        /* 0x38 */
    int32_t  index_not_last;    /* 0x3c */
    int32_t  final_scan;        /* 0x40 */
    int32_t  nonstd_dark;       /* 0x44 (MFSBaseLib.s 0x135c4c) */
    int32_t  index_last;        /* 0x48 (MFSBaseLib.s 0x134684) */
    uint8_t  diffuser_bits;     /* 0x4c: 1 << (diffuser_type + 1) for 1..6; 0x04 in DoSetupV4 */
    uint8_t  exp_ir;            /* 0x4d: IR exposure in percent (default 100 = 0x64) */
    uint8_t  diffuser_on;       /* 0x4e: Grain Dissolver / diffuser enabled */
    uint8_t  manual_focus_keep; /* 0x4f: 1 when focus == -0x8000 (desc[62] |= 0x02) */
    uint8_t  subx_half;         /* 0x50: 1 when double-clock index/bank (halves xsub) */
} sp_t;

/* flags in sp_t.flags */
enum {
    SPF_IR          = 0x0001,
    SPF_MULTI_SCAN  = 0x0002,
    SPF_0004        = 0x0004,
    SPF_FOCUS       = 0x0008,
    SPF_0010        = 0x0010,
    SPF_MULTISAMPLE = 0x0020,
    SPF_BASE2400    = 0x0040,
    SPF_0080        = 0x0080,
    SPF_0100        = 0x0100,
    SPF_0800        = 0x0800,
    SPF_PIXELMODE   = 0x1000, /* do not derive resolution from extent */
    SPF_4000        = 0x4000,
    SPF_EXTENDED    = 0x8000,
};

/* Host-side copy of GetScannerAbilityEx output. */
typedef struct {
    char     vendor[20], product[12];
    char     revision[5];
    uint32_t flags;
    uint32_t flags2;
    uint16_t optical;
    uint16_t max_x, max_y, max_x2, max_y2;
    uint16_t f62;
    uint16_t f64;
    uint8_t  f68, f69, f6a, f6b;
    uint8_t  align_lineart, align_gray, align_color;
    uint8_t  f6f, f70, f71;
    uint32_t f76;
    uint16_t f7a, f7c;
    uint16_t shading_target;
    uint16_t max_pixels, max_lines; /* inquiry bytes 81-84 */
} ability_t;

struct dse5400 {
    dse5400_transport *t;
    dse5400_log_fn log;
    void *log_ud;
    int verbose;
    int cmd_delay_us;

    /* cancellation state (Audit Fix #11) */
    dse5400_cancel_fn cancel_cb;
    void *cancel_ud;
    volatile int cancelled;

    /* AV library state */
    int last_error;
    int need_release;
    int busy;
    int scanning;
    int read_failed;
    int calibrating;       /* toc+0x3790 */
    int init_calibration;
    int dark_phase;        /* toc+0x37a4: 1 during DoSetupV4 dark pass */
    int first_line_pending;/* toc+0x37a8: 1 before first RGBI chunk of a double-clock scan */
    int double_clock;      /* toc+0x37ac: 1 when xres > 1350 && !calibrating */
    int dark_only;         /* toc+0x37b0: 1 if DoSetupV4 runs dark pass only */
    int first_init;
    uint32_t caps;
    int ability_valid;
    int flag4000;
    int speed_mode;
    int lineart;
    int is16;
    int ir_mode;           /* 1 when SPF_IR && (cal_mode == 2 || 3) */
    int cal_mode;          /* 3 for Elite 5400 (product_type == 11) */
    uint16_t image_mode;
    uint16_t b0d;
    uint16_t line_bytes;      /* bytes per output line (RGB or gray, pre-IR expansion) */
    uint16_t scan_line_bytes; /* bytes per scanner sub-line */
    uint16_t aaa2;
    uint16_t req_pixels;
    uint16_t req_lines;
    uint16_t scan_pixels;
    uint16_t scan_lines;
    uint16_t saved_line_bytes, saved_scan_line_bytes;
    int multisample;
    int load_cache;
    uint16_t xsub;            /* 5400 / y resolution (halved if sp_t.subx_half) */
    uint16_t ulx5400;
    uint16_t white_target[4];
    ability_t ab;
    uint32_t raw_remaining;   /* bytes still to READ from scanner (logical) */
    uint32_t out_remaining;   /* bytes still to hand to caller */
    uint16_t ring_count;
    uint16_t line_distance;
    uint32_t chunk_bytes;
    uint32_t leftover;
    uint8_t *leftover_ptr;
    uint32_t pack_size;       /* logical chunk size r29 */
    uint32_t b1d2;
    uint32_t y_line;
    int scanner_type;         /* INQUIRY byte 91 */
    int mirror;
    uint16_t b200, b202;
    uint16_t optical_res;
    uint8_t yscale;           /* 0 native, 1 accumulate, 2 upscale */
    uint8_t xscale;
    uint32_t delivered;
    int one_line;
    int gray_from_color;
    int focus_flag;
    uint8_t state;
    double ae_override[3];
    uint16_t focus_param;
    int multi_scan;
    uint32_t *accum;
    uint32_t ystep, yacc, yden;
    uint32_t cal_count;
    uint16_t base_unit;
    int16_t  last_focus;      /* initialized to -150 (0xff6a) */

    uint8_t *pack_buf;        /* unpacked / 1x or 2x staging buffer */
    uint8_t *ir_pack_buf;     /* raw 2x or 3x wire buffer for IR / IR+MS reads */
    uint8_t *prev_rgb;        /* saved last RGB line for 1-line double-clock shift */

    /* Active scan flags saved for shading bank selection & CorrectIRShd */
    uint8_t active_diffuser;
    uint8_t active_subx_half;
    uint8_t active_nonstd_dark;
    uint8_t gain_code[3];     /* {0x19, 0x19, 0x19} from CBaseMethod2890::GetGainCode */
    double  ir_crosstalk_k;   /* k for CorrectIRShd: IR = clamp((IR - k*R) * scale) */

    /* Multi-bank FS-V4 shading cache (each bank: 4 ch x 5400 x u16 = 0xa8c0 B) */
    uint16_t dark_raw[SHD_CH][SHD_W];       /* temp dark raw (bank 0) */
    uint16_t white_raw[SHD_CH][SHD_W];      /* temp white raw (bank 1) */
    uint16_t white[SHD_CH][SHD_W];          /* whiteAvgofNormal.bin (bank 2) */
    uint16_t white_dblclk[SHD_CH][SHD_W];   /* whiteAvgofDoubleClock.bin (bank 3) */
    uint16_t white_diffuser[SHD_CH][SHD_W]; /* whiteAvgofDiffuser.bin (bank 4) */
    uint16_t dark[SHD_CH][SHD_W];           /* darkAvgofNormal.bin (bank 5) */
    uint16_t dark_dblclk[SHD_CH][SHD_W];    /* darkAvgofDoubleClock.bin (bank 6) */
    uint16_t dark_diffuser[SHD_CH][SHD_W];  /* darkAvgofDiffuser.bin (bank 7) */
    uint16_t dark_nonstd[SHD_CH][SHD_W];    /* DarkCalibrationV4 output (bank 8) */
    int have_shading;

    /* acceleration table work area */
    uint8_t  acc_table[1000];
    uint32_t acc_a, acc_b;
    uint16_t acc_start, acc_end;

    /* CBaseScannerAVI / high level state */
    uint8_t  base_state;
    int      setup_done;
    uint16_t base_exp[3];
    uint16_t max_exp, min_exp;
    uint16_t cal_extra[4];    /* LE16 words at fmt+0x21..+0x25 plus byte +0x27 */
    uint8_t  cal_fmt_raw[CAL_FMT_LEN];
    int      holder_type;     /* last READ 0x87 byte 0 */
    int      frame_count;
    int      carriage_out;
    int      firmware_checked;
    uint8_t  inquiry[96];
    char     firmware_path[1024];

    /* research hooks (src/research.c) */
    uint16_t probe_yres;      /* != 0: send this vertical resolution unchanged */
    float *dbg_var;           /* != NULL: per-sample variance of multi-sample copies */
    float *dbg_dev;           /* != NULL: first copy minus the mean (sensor noise, signed) */

    /* experimental processing inside dse5400_scan_minolta, before the film curves */
    const dse5400_enhance_params *enhance;
    dse5400_enhance_info enhance_info;

    /* Minolta preview: AE result of the last previewed frame */
    struct {
        int valid, frame, film, holder;
        double gain[3];
        int black[3];
        uint16_t *tab;        /* 3 x 65536 final film curves */
    } ae_cache;
};

/* cancellation helper */
static inline int dse5400i_should_cancel(const dse5400 *s)
{
    if (!s) return 0;
    if (s->cancelled) return 1;
    if (s->cancel_cb && s->cancel_cb(s->cancel_ud)) return 1;
    return 0;
}

/* avision.c */
int  av_command(dse5400 *s, const uint8_t *cdb, int cdblen, enum dse5400_dir dir, void *data, uint32_t len);
int  av_test_unit_ready(dse5400 *s);
int  av_inquiry(dse5400 *s, uint8_t buf[96]);
int  av_reserve(dse5400 *s);
int  av_release(dse5400 *s);
int  av_scan(dse5400 *s, uint8_t flags);
int  av_set_window(dse5400 *s, uint32_t len, const uint8_t *buf);
int  av_read(dse5400 *s, uint8_t dtc, uint32_t len, void *buf);
int  av_send(dse5400 *s, uint8_t dtc, uint16_t qual, uint32_t len, const void *buf);
int  av_object_position(dse5400 *s, uint8_t op);
int  av_is_ready(dse5400 *s, unsigned ticks);
void av_delay_ticks(unsigned ticks);
unsigned av_now_ticks(void);
void dse5400_logf(dse5400 *s, int level, const char *fmt, ...) __attribute__((format(printf, 3, 4)));

/* avlib.c */
int  avl_initialize_driver(dse5400 *s);
int  avl_get_scanner_ability(dse5400 *s);
int  avl_get_calibration_format(dse5400 *s, uint8_t fmt[CAL_FMT_LEN]);
int  avl_reset_to_initial_state(dse5400 *s, uint8_t mode);
int  avl_check_scanner_state(dse5400 *s, int what, uint8_t *state);
int  avl_find_scanner(dse5400 *s);
int  avl_initialize_scanner(dse5400 *s);
int  avl_initialize_scanner_cb(dse5400 *s, dse5400_progress_fn cb, void *ud);
int  avl_do_calibration(dse5400 *s);
int  avl_do_setup_v4(dse5400 *s, dse5400_progress_fn cb, void *ud);
int  avl_dark_calibration(dse5400 *s, const double exp[3], uint8_t diffuser_type);
int  avl_set_scan_parameter(dse5400 *s, const sp_t *p);
int  avl_start_scan(dse5400 *s);
int  avl_read_scan(dse5400 *s, void *dst, uint32_t len);
int  avl_stop_scan(dse5400 *s);
int  avl_paper_feed(dse5400 *s);
int  avl_read_holder(dse5400 *s, uint8_t info[8]);
int  avl_send_holder_control(dse5400 *s, uint8_t frame);
int  avl_set_optical_control(dse5400 *s, int16_t pos, int force);
int  avl_set_gamma_table(dse5400 *s, const uint8_t *table, uint8_t channel, uint32_t size);
int  avl_read_button(dse5400 *s, int *pressed);
int  avl_download_firmware(dse5400 *s, const char *path, int *downloaded);
void avl_temp_scan_parameter(dse5400 *s, sp_t *p, int diffuser, int dblclk);
uint16_t avl_get_acc_table(dse5400 *s, const uint8_t req[24]); /* returns table length */
void avl_correct_ir_shd(dse5400 *s, uint16_t *rgbi, uint32_t pixels, uint32_t start, uint32_t sub,
                        int use_diffuser, int use_dblclk, int use_nonstd_dark);

/* scanner.c */
uint8_t *dse5400_resample16(const uint16_t *src, int sw, int sh, int ch, int dw, int dh);

/* merge.c: mean of n samples (stride apart), rejecting outliers from n >= 4 */
double dse5400_robust_mean16(const uint16_t *v, unsigned n, size_t stride);

/* calib.c */
uint16_t cal_bubble_average(uint16_t *v, unsigned n);
uint16_t *cal_average(const uint8_t fmt[CAL_FMT_LEN], uint32_t count, const uint8_t *raw);
void cal_dark_shading(dse5400 *s, const uint8_t fmt[CAL_FMT_LEN], uint32_t count, uint16_t *dark);
void cal_white_shading(dse5400 *s, const uint8_t fmt[CAL_FMT_LEN], uint32_t count, uint16_t *white);
int  cal_dark_smooth(uint16_t *dark, uint32_t count, unsigned channels);

/* mtf.c: recompute MTF50 / Nyquist / sigma of direction t */
void dse5400i_mtf_stats(dse5400_mtf_profile *pr, int t);

/* profiles.c: uncalibrated on Elite 5400 until measured on real hardware */
extern const char dse5400i_default_mtf_1x[], dse5400i_default_mtf_multi[], dse5400i_default_noise[];

#endif
