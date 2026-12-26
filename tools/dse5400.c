/*
 * dse5400 - command line front end for the Minolta DiMAGE Scan Elite 5400
 * (Mark I, Model 2890, USB 0686:400e, FS-V4) user-space driver.
 */
#include "dse5400.h"
#include "../src/dse5400_internal.h"
#include "../src/escl.h"
#include "../src/ir_clean.h"
#include "../src/transport.h"
#include "version.h"

#ifdef __APPLE__
#include <CoreGraphics/CoreGraphics.h>
#endif

#include <ctype.h>
#include <errno.h>
#include <getopt.h>
#include <limits.h>
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

static int g_verbose = 1;
static int g_last_focus = DSE5400_FOCUS_AUTO;
static uint8_t *g_icc;      /* MLTF5400p.icc ("Posi Linear") */
static size_t g_icc_len;
static char g_icc_path[PATH_MAX];
static uint8_t *g_icc_n;    /* MLTF5400n.icc ("Nega Input") */
static size_t g_icc_n_len;
static int g_progress_tty;
static FILE *g_trace_log;

/* Audit Fix #11: safe SIGINT/SIGTERM cancellation */
static volatile sig_atomic_t g_cancel_sig = 0;

static void on_signal(int sig)
{
    g_cancel_sig = sig;
}

static int is_cancelled(void *ud)
{
    (void)ud;
    return g_cancel_sig != 0;
}

static void install_signal_handlers(void)
{
    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_handler = on_signal;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
}

static void put_be32_buf(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)v;
}

static void put_be16_buf(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)v;
}

#ifdef __APPLE__
static const uint8_t *system_icc(int which, size_t *len)
{
    static uint8_t *icc[3];
    static size_t n[3];
    if (!icc[which]) {
        CGColorSpaceRef cs = CGColorSpaceCreateWithName(
            which == 2 ? kCGColorSpaceGenericGrayGamma2_2
                       : which ? kCGColorSpaceLinearGray : kCGColorSpaceLinearSRGB);
        CFDataRef d = cs ? CGColorSpaceCopyICCData(cs) : NULL;
        if (d && (icc[which] = malloc((size_t)CFDataGetLength(d)))) {
            n[which] = (size_t)CFDataGetLength(d);
            memcpy(icc[which], CFDataGetBytePtr(d), n[which]);
        }
        if (d) CFRelease(d);
        if (cs) CGColorSpaceRelease(cs);
    }
    *len = n[which];
    return icc[which];
}
#else
/* Audit Fix #7: minimal valid static ICC v2.1 profiles for Linux builds
 * (no CoreGraphics dependency). */
static size_t icc_add_tag(uint8_t *buf, size_t off, uint32_t *tag_rec,
                          const char sig[4], const void *data, size_t dlen)
{
    size_t pad = (4 - (dlen & 3)) & 3;
    memcpy(tag_rec, sig, 4);
    put_be32_buf((uint8_t *)tag_rec + 4, (uint32_t)off);
    put_be32_buf((uint8_t *)tag_rec + 8, (uint32_t)dlen);
    memcpy(buf + off, data, dlen);
    if (pad) memset(buf + off + dlen, 0, pad);
    return off + dlen + pad;
}

static size_t build_icc_desc(uint8_t *out, const char *text)
{
    size_t tl = strlen(text) + 1;
    memset(out, 0, 12 + tl + 78);
    memcpy(out, "desc", 4);
    put_be32_buf(out + 8, (uint32_t)tl);
    memcpy(out + 12, text, tl);
    /* Apple/Unicode/ScriptCode trailing reserved fields (zeroed) */
    return 12 + tl + 78;
}

static size_t build_icc_text(uint8_t *out, const char *text)
{
    size_t tl = strlen(text) + 1;
    memset(out, 0, 8);
    memcpy(out, "text", 4);
    memcpy(out + 8, text, tl);
    return 8 + tl;
}

static void build_icc_xyz(uint8_t out[20], int32_t x, int32_t y, int32_t z)
{
    memset(out, 0, 20);
    memcpy(out, "XYZ ", 4);
    put_be32_buf(out + 8, (uint32_t)x);
    put_be32_buf(out + 12, (uint32_t)y);
    put_be32_buf(out + 16, (uint32_t)z);
}

static size_t build_icc_curv_gamma(uint8_t *out, uint16_t u8f8_gamma, int identity)
{
    memset(out, 0, 16);
    memcpy(out, "curv", 4);
    if (identity) {
        put_be32_buf(out + 8, 0);
        return 12;
    }
    put_be32_buf(out + 8, 1);
    put_be16_buf(out + 12, u8f8_gamma);
    return 14;
}

static uint8_t *build_minimal_icc(int which, size_t *out_len)
{
    /* which: 0 = Linear sRGB, 1 = Linear Gray, 2 = Gray Gamma 2.2 */
    const int is_rgb = (which == 0);
    const uint32_t ntags = is_rgb ? 9u : 4u;
    uint8_t *buf = calloc(1, 1024);
    if (!buf) { *out_len = 0; return NULL; }

    /* ICC header (128 bytes) */
    memcpy(buf + 8, "\x02\x10\x00\x00", 4);       /* version 2.1.0 */
    memcpy(buf + 12, "mntr", 4);                  /* display profile */
    memcpy(buf + 16, is_rgb ? "RGB " : "GRAY", 4);/* color space */
    memcpy(buf + 20, "XYZ ", 4);                  /* PCS */
    put_be16_buf(buf + 24, 2026);                 /* creation date */
    put_be16_buf(buf + 26, 1);
    put_be16_buf(buf + 28, 1);
    memcpy(buf + 36, "acsp", 4);                  /* signature */
    /* D50 illuminant */
    put_be32_buf(buf + 68, 0x0000F6D6u);
    put_be32_buf(buf + 72, 0x00010000u);
    put_be32_buf(buf + 76, 0x0000D32Du);

    put_be32_buf(buf + 128, ntags);
    size_t off = 132 + (size_t)ntags * 12;
    uint32_t ti = 0;
    uint8_t tmp[256];
    size_t dl;

    const char *desc = which == 0 ? "Linear sRGB"
                     : which == 1 ? "Linear Gray"
                                  : "Gray Gamma 2.2";
    dl = build_icc_desc(tmp, desc);
    off = icc_add_tag(buf, off, (uint32_t *)(buf + 132 + (ti++) * 12), "desc", tmp, dl);

    dl = build_icc_text(tmp, "Public Domain (dse5400 minimal ICC)");
    off = icc_add_tag(buf, off, (uint32_t *)(buf + 132 + (ti++) * 12), "cprt", tmp, dl);

    /* D50 media white point */
    build_icc_xyz(tmp, 0x0000F6D6, 0x00010000, 0x0000D32D);
    off = icc_add_tag(buf, off, (uint32_t *)(buf + 132 + (ti++) * 12), "wtpt", tmp, 20);

    if (is_rgb) {
        /* sRGB primaries adapted to D50 (s15Fixed16) */
        build_icc_xyz(tmp, 0x00006FA2, 0x000038F5, 0x00000390); /* rXYZ */
        off = icc_add_tag(buf, off, (uint32_t *)(buf + 132 + (ti++) * 12), "rXYZ", tmp, 20);
        build_icc_xyz(tmp, 0x00006299, 0x0000B785, 0x000018DA); /* gXYZ */
        off = icc_add_tag(buf, off, (uint32_t *)(buf + 132 + (ti++) * 12), "gXYZ", tmp, 20);
        build_icc_xyz(tmp, 0x000024A0, 0x00000F84, 0x0000B6CF); /* bXYZ */
        off = icc_add_tag(buf, off, (uint32_t *)(buf + 132 + (ti++) * 12), "bXYZ", tmp, 20);

        dl = build_icc_curv_gamma(tmp, 0x0100, 1); /* identity linear TRC */
        off = icc_add_tag(buf, off, (uint32_t *)(buf + 132 + (ti++) * 12), "rTRC", tmp, dl);
        off = icc_add_tag(buf, off, (uint32_t *)(buf + 132 + (ti++) * 12), "gTRC", tmp, dl);
        off = icc_add_tag(buf, off, (uint32_t *)(buf + 132 + (ti++) * 12), "bTRC", tmp, dl);
    } else {
        /* which == 1: linear identity, which == 2: gamma 2.2 (2.2 * 256 = 563 = 0x0233) */
        dl = build_icc_curv_gamma(tmp, 0x0233, which == 1);
        off = icc_add_tag(buf, off, (uint32_t *)(buf + 132 + (ti++) * 12), "kTRC", tmp, dl);
    }

    put_be32_buf(buf, (uint32_t)off);
    *out_len = off;
    return buf;
}

static const uint8_t *system_icc(int which, size_t *len)
{
    static uint8_t *icc[3];
    static size_t n[3];
    if (which < 0 || which > 2) { *len = 0; return NULL; }
    if (!icc[which]) icc[which] = build_minimal_icc(which, &n[which]);
    *len = n[which];
    return icc[which];
}
#endif

static const uint8_t *linear_icc(int gray, size_t *len) { return system_icc(gray ? 1 : 0, len); }
static const uint8_t *gray22_icc(size_t *len) { return system_icc(2, len); }

static const char *support_path(const char *name, char *b, size_t n)
{
    dse5400_support_path(name, b, n);
    return b;
}

static void mkdir_p(const char *path)
{
    char tmp[PATH_MAX];
    snprintf(tmp, sizeof tmp, "%s", path);
    for (char *q = tmp + 1; *q; q++) {
        if (*q == '/') {
            *q = 0;
            mkdir(tmp, 0755);
            *q = '/';
        }
    }
    mkdir(tmp, 0755);
}

static void usage(void)
{
    fprintf(stderr,
"usage: dse5400                      interactive menu with instructions\n"
"       dse5400 [global options] <command> [command options]\n"
"\n"
"commands:\n"
"  info                      scanner identification and capabilities\n"
"  holder                    show the inserted film holder (FH-M10 / FH-S10)\n"
"  init                      warm up the lamp and run DoSetupV4 calibration\n"
"  frame <n>                 move the holder to frame n\n"
"  eject                     eject the film holder\n"
"  home                      return the carriage to its home position\n"
"  reset                     reset the scanner and wait until it is ready\n"
"  focus <pos>               move the focus motor (-190..190)\n"
"  autofocus [--frame n]     run the autofocus sequence\n"
"  preview -o file.tiff      675 dpi preview of the current/selected frame\n"
"  scan -o file.tiff         scan one frame (default 5400 dpi)\n"
"  scan-all -o prefix        scan every frame of the holder (prefix-N.tiff);\n"
"                            --frames n: only frames 1..n\n"
"  clean-ir IN.tiff -o OUT.tiff [--ir normal|strong] [--save-mask mask.tiff]\n"
"                            [--no-silver-guard]\n"
"                            run IR dust/scratch cleaning on a 4-ch RGBI TIFF\n"
"  watch-button [--once] [--interval-ms N] [--exec <cmd>]\n"
"                            poll Quick Scan button (0xA1) under advisory usb.lock\n"
"  probe [--stage 1..5] [--yes] [--log trace.log] [-o out.tiff]\n"
"                            staged hardware bring-up diagnostics:\n"
"                              1: read-only ID, holder, cal fmt, light, button\n"
"                              2: home + clamped focus nudge (asks y/N or --yes)\n"
"                              3: lamp warm-up + DoSetupV4 + bank summary\n"
"                              4: GD toggle + button + 675 dpi preview\n"
"                              5: 5400 dpi (or --area) RGB+IR+GD + IR clean stats\n"
"  convert IN.tiff -o OUT.tiff --film bw-nega|nega [--scan-exposure f]\n"
"                            apply Minolta negative processing to a raw scan\n"
"  mtf FILE                  measure sharpness (MTF) on a slanted-edge scan\n"
"  deblur FILE.dng... [--level low|high] [-o OUT.dng]\n"
"                            reduce camera blur (missed focus) in DNGs\n"
"  research [nyquist|focus|jitter|yres|all|mtf|grain|noise] [--frame n] [-o dir]\n"
"                            measure scanner optics/noise or calibrate profiles\n"
"  serve [--port n] [--name s] [--film type] [--local]\n"
"        [--watch-button] [--button-cmd <cmd>]\n"
"                            AirScan (eSCL) server for Image Capture & Preview\n"
"  service start|stop|status background LaunchAgent (macOS)\n"
"\n"
"global options:\n"
"  --sim                     use the built-in FS-V4 simulator instead of USB\n"
"  --firmware <file>         DS_Elite5400.BIN for opt-in firmware check\n"
"  --profile <file.icc>      input ICC profile (default: MLTF5400p.icc)\n"
"  --no-profile              do not embed an ICC profile\n"
"  --firmware-update         opt-in: allow sending DS_Elite5400.BIN if asked\n"
"                            (OFF by default; never needed for normal scanning)\n"
"  -v / -q                   more / less output (repeat -v for protocol traces)\n"
"\n"
"scan options:\n"
"  --frame <n>               frame number (default: current)\n"
"  --dpi <n>                 output resolution 50..5400 (default 5400)\n"
"  --bits <8|16>             bits per channel (default 16)\n"
"  --film <type>             posi, nega, bw-posi, bw-nega (default posi)\n"
"  --exposure <r,g,b|f>      exposure factors (default: film standard)\n"
"  --ev <stops>              exposure correction applied to all channels\n"
"  --focus <pos|auto|keep>   focus position (keep sends -0x8000 / desc[62]|=0x02)\n"
"  --area <x,y,w,h>          crop in pixels at output resolution\n"
"  --samples <1|2|4|8>       multi-sample scanning (default 1)\n"
"  --diffuser|--gd <auto|on|off>\n"
"                            Grain Dissolver (default auto: ON with color IR)\n"
"  --ir <off|normal|strong>  4th-channel IR dust/scratch cleaning (default off)\n"
"  --ir-capture-only         capture raw IR plane without cleaning\n"
"  --save-ir[=path]          also write 16-bit grayscale IR sidecar TIFF\n"
"  --save-mask <path>        also write 8-bit IR defect mask TIFF\n"
"  --rgbi                    write 4-channel 16-bit RGBI TIFF (ExtraSamples=0)\n"
"  --no-silver-guard         disable silver-halide B&W auto-guard for IR clean\n"
"  --minolta                 negatives: Minolta processing (default for TIFF)\n"
"  --invert                  negatives: simple per-channel inversion\n"
"  --raw                     no host-side gain / raw negative (no Minolta curves)\n"
"  --format <tiff|dng>       dng: raw linear DNG with MLTF5400p.icc matrix\n"
"                            (default for negative DNG is raw unless --minolta)\n"
"  --hdr[=ev]                DNG only: second pass ev stops brighter (default 2)\n"
"  --dng-bits <half|32|16>   DNG sample type with multi-sample/HDR (default half)\n"
"  --af <fast|classic>       autofocus mode: fast (default) or classic\n"
"  --experimental <list>     sharpen, denoise-low|denoise-high (comma-separated)\n"
"  --deblur <off|low|high>   reduce camera blur (missed focus)\n"
"  --flip-x / --flip-y       mirror the image\n"
"  --rotate <90|180|270>     rotate clockwise\n"
"  --frames <n>              scan-all: only frames 1..n\n");
}

static void on_log(void *ud, int level, const char *msg)
{
    (void)ud;
    if (g_trace_log) {
        fprintf(g_trace_log, "%s%s\n", level <= 1 ? "" : "  ", msg);
        fflush(g_trace_log);
    }
    if (level <= g_verbose) {
        if (g_progress_tty) fputs("\r\033[K", stderr);
        fprintf(stderr, "%s%s\n", level <= 1 ? "" : "  ", msg);
    }
}

static void on_progress(void *ud, const char *stage, double f)
{
    (void)ud;
    if (g_verbose < 1) return;
    if (g_progress_tty) {
        if (f >= 0) fprintf(stderr, "\r\033[K%s %3.0f%%", stage, f * 100);
        else fprintf(stderr, "\r\033[K%s...", stage);
        fflush(stderr);
    } else if (f < 0) {
        fprintf(stderr, "%s...\n", stage);
    }
}

static void done_progress(void)
{
    if (g_progress_tty && g_verbose >= 1) fputs("\r\033[K", stderr);
}

static const char *find_firmware(const char *argv0)
{
    static char buf[PATH_MAX];
    const char *env = getenv("DSE5400_FIRMWARE");
    if (env && access(env, R_OK) == 0) return env;
    const char *cands[] = {
        "DS_Elite5400.BIN",
        "firmware/DS_Elite5400.BIN",
        "/usr/local/share/dse5400/DS_Elite5400.BIN",
        "/opt/homebrew/share/dse5400/DS_Elite5400.BIN",
    };
    for (size_t i = 0; i < sizeof cands / sizeof *cands; i++)
        if (access(cands[i], R_OK) == 0) return cands[i];
    const char *slash = strrchr(argv0, '/');
    if (slash) {
        snprintf(buf, sizeof buf, "%.*s/../share/dse5400/DS_Elite5400.BIN", (int)(slash - argv0), argv0);
        if (access(buf, R_OK) == 0) return buf;
    }
    return NULL;
}

static void load_profile(const char *argv0, const char *explicit_path)
{
    char buf[PATH_MAX], buf2[PATH_MAX];
    const char *cands[10];
    int n = 0;
    if (explicit_path) {
        cands[n++] = explicit_path;
    } else {
        const char *env = getenv("DSE5400_PROFILE");
        if (env) cands[n++] = env;
        cands[n++] = "MLTF5400p.icc";
        cands[n++] = "profiles/MLTF5400p.icc";
        cands[n++] = "/usr/local/share/dse5400/MLTF5400p.icc";
        cands[n++] = "/opt/homebrew/share/dse5400/MLTF5400p.icc";
        const char *slash = strrchr(argv0, '/');
        if (slash) {
            snprintf(buf, sizeof buf, "%.*s/../share/dse5400/MLTF5400p.icc", (int)(slash - argv0), argv0);
            cands[n++] = buf;
            snprintf(buf2, sizeof buf2, "%.*s/../profiles/MLTF5400p.icc", (int)(slash - argv0), argv0);
            cands[n++] = buf2;
        }
    }
    for (int i = 0; i < n; i++) {
        FILE *f = fopen(cands[i], "rb");
        if (!f) continue;
        uint8_t hdr[132];
        fseek(f, 0, SEEK_END);
        long len = ftell(f);
        fseek(f, 0, SEEK_SET);
        if (len < 132 || len > (1 << 20) || fread(hdr, 1, 132, f) != 132 || memcmp(hdr + 36, "acsp", 4)) {
            fclose(f);
            if (explicit_path) fprintf(stderr, "dse5400: %s is not an ICC profile\n", cands[i]);
            continue;
        }
        g_icc = malloc((size_t)len);
        fseek(f, 0, SEEK_SET);
        if (g_icc && fread(g_icc, 1, (size_t)len, f) == (size_t)len) {
            g_icc_len = (size_t)len;
            snprintf(g_icc_path, sizeof g_icc_path, "%s", cands[i]);
        } else {
            free(g_icc);
            g_icc = NULL;
        }
        fclose(f);
        if (g_icc) {
            char np[PATH_MAX];
            snprintf(np, sizeof np, "%s", g_icc_path);
            char *q = strstr(np, "MLTF5400p.icc");
            if (q) {
                memcpy(q, "MLTF5400n.icc", 13);
                FILE *fn = fopen(np, "rb");
                if (fn) {
                    fseek(fn, 0, SEEK_END);
                    long nl = ftell(fn);
                    fseek(fn, 0, SEEK_SET);
                    if (nl > 132 && nl < (1 << 20) && (g_icc_n = malloc((size_t)nl)) &&
                        fread(g_icc_n, 1, (size_t)nl, fn) == (size_t)nl)
                        g_icc_n_len = (size_t)nl;
                    else { free(g_icc_n); g_icc_n = NULL; }
                    fclose(fn);
                }
            }
            return;
        }
    }
    if (explicit_path) fprintf(stderr, "dse5400: cannot read profile %s\n", explicit_path);
}

static int parse_film(const char *s, dse5400_film *f)
{
    if (!strcmp(s, "posi") || !strcmp(s, "slide") || !strcmp(s, "positive")) *f = DSE5400_FILM_POSITIVE_COLOR;
    else if (!strcmp(s, "nega") || !strcmp(s, "negative")) *f = DSE5400_FILM_NEGATIVE_COLOR;
    else if (!strcmp(s, "bw-posi")) *f = DSE5400_FILM_POSITIVE_BW;
    else if (!strcmp(s, "bw-nega") || !strcmp(s, "bw")) *f = DSE5400_FILM_NEGATIVE_BW;
    else return -1;
    return 0;
}

static int parse_gd(const char *s, dse5400_gd_mode *g)
{
    if (!strcmp(s, "auto")) *g = DSE5400_GD_AUTO;
    else if (!strcmp(s, "on") || !strcmp(s, "1")) *g = DSE5400_GD_ON;
    else if (!strcmp(s, "off") || !strcmp(s, "0")) *g = DSE5400_GD_OFF;
    else return -1;
    return 0;
}

static int parse_ir(const char *s, dse5400_ir_mode *m)
{
    if (!strcmp(s, "off") || !strcmp(s, "0")) *m = DSE5400_IR_OFF;
    else if (!strcmp(s, "normal") || !strcmp(s, "on") || !strcmp(s, "1")) *m = DSE5400_IR_NORMAL;
    else if (!strcmp(s, "strong") || !strcmp(s, "high") || !strcmp(s, "2")) *m = DSE5400_IR_STRONG;
    else return -1;
    return 0;
}

static const char *holder_name(dse5400_holder h)
{
    switch (h) {
    case DSE5400_HOLDER_NONE:  return "none";
    case DSE5400_HOLDER_STRIP: return "35 mm strip (FH-M10)";
    case DSE5400_HOLDER_SLIDE: return "35 mm slide (FH-S10)";
    default:                   return "unknown";
    }
}

static int is_negative(dse5400_film f)
{
    return f == DSE5400_FILM_NEGATIVE_COLOR || f == DSE5400_FILM_NEGATIVE_BW;
}

static int check(int r, dse5400 *s, const char *what)
{
    if (r == DSE5400_OK) return 0;
    done_progress();
    if (r == DSE5400_ERR_CANCELLED) {
        fprintf(stderr, "dse5400: %s: cancelled; parking carriage home\n", what);
        return 1;
    }
    int code = dse5400_last_error(s);
    if (r == DSE5400_ERR_SCANNER && (code == 0x67 || code == 0x68 || code == 0x69 || code == 0xd1)) {
        fprintf(stderr, "dse5400: %s: the scanner reports a film holder problem (code 0x%02x: %s).\n"
                "  Check that the front door is closed and the FH-M10/FH-S10 holder is fully\n"
                "  seated, then retry (or run 'dse5400 reset').\n",
                what, code, dse5400_scanner_error_text(code));
        return 1;
    }
    if (r == DSE5400_ERR_SCANNER || r == DSE5400_ERR_IO)
        fprintf(stderr, "dse5400: %s: %s (scanner code 0x%02x: %s)\n", what, dse5400_strerror(r),
                code, dse5400_scanner_error_text(code));
    else
        fprintf(stderr, "dse5400: %s: %s\n", what, dse5400_strerror(r));
    return 1;
}

static void print_ir_stats(const char *label, const dse5400_ir_reg_stats *st)
{
    if (!st || (st->tiles_x == 0 && st->tiles_y == 0)) return;
    fprintf(stderr,
            "%s: tiles %dx%d (valid %d/%d), shift mean=(%+.3f, %+.3f) "
            "dx=[%+.3f..%+.3f] dy=[%+.3f..%+.3f] var=(%.4f, %.4f)\n",
            label, st->tiles_x, st->tiles_y, st->valid_tiles,
            st->tiles_x * st->tiles_y,
            st->mean_dx, st->mean_dy,
            st->min_dx, st->max_dx,
            st->min_dy, st->max_dy,
            st->var_dx, st->var_dy);
}

static void derive_sidecar_path(const char *base, const char *suffix, char *out, size_t n)
{
    const char *dot = strrchr(base, '.');
    const char *slash = strrchr(base, '/');
    if (dot && (!slash || dot > slash))
        snprintf(out, n, "%.*s%s%s", (int)(dot - base), base, suffix, dot);
    else
        snprintf(out, n, "%s%s.tiff", base, suffix);
}

/* geometric post-processing */
static void flip_x(dse5400_image *im)
{
    size_t bpp = im->stride / (size_t)im->width;
    uint8_t tmp[16];
    if (bpp > sizeof tmp) return;
    for (int y = 0; y < im->height; y++) {
        uint8_t *row = im->data + (size_t)y * im->stride;
        for (int a = 0, b = im->width - 1; a < b; a++, b--) {
            memcpy(tmp, row + (size_t)a * bpp, bpp);
            memcpy(row + (size_t)a * bpp, row + (size_t)b * bpp, bpp);
            memcpy(row + (size_t)b * bpp, tmp, bpp);
        }
    }
}

static void flip_y(dse5400_image *im)
{
    uint8_t *tmp = malloc(im->stride);
    if (!tmp) return;
    for (int a = 0, b = im->height - 1; a < b; a++, b--) {
        memcpy(tmp, im->data + (size_t)a * im->stride, im->stride);
        memcpy(im->data + (size_t)a * im->stride, im->data + (size_t)b * im->stride, im->stride);
        memcpy(im->data + (size_t)b * im->stride, tmp, im->stride);
    }
    free(tmp);
}

static int rotate90(dse5400_image *im)
{
    size_t bpp = im->stride / (size_t)im->width;
    int nw = im->height, nh = im->width;
    uint8_t *d = malloc((size_t)nw * (size_t)nh * bpp);
    if (!d) return -1;
    for (int y = 0; y < im->height; y++)
        for (int x = 0; x < im->width; x++)
            memcpy(d + ((size_t)x * (size_t)nw + (size_t)(nw - 1 - y)) * bpp,
                   im->data + (size_t)y * im->stride + (size_t)x * bpp, bpp);
    free(im->data);
    im->data = d;
    im->width = nw;
    im->height = nh;
    im->stride = (size_t)nw * bpp;
    return 0;
}

typedef struct {
    dse5400_scan_params p;
    const char *out;
    const char *save_ir_path;
    const char *save_mask_path;
    int save_ir;
    int rgbi;
    int invert, fx, fy, rot;
    double ev;
    int display;
    int minolta_explicit;
    int raw_explicit;
    int no_profile;
    int dng;
    double hdr_ev;
    int dng_bits;
    int frames;
    int deblur;
    int x_sharpen;
    int x_denoise;
} scan_opts;

static int frames_to_scan(const scan_opts *o, const dse5400_holder_info *h)
{
    return o->frames > 0 && o->frames < h->frames ? o->frames : h->frames;
}

static int parse_deblur(const char *v)
{
    return !strcmp(v, "off") ? DSE5400_DEBLUR_OFF : !strcmp(v, "low") ? DSE5400_DEBLUR_LOW
         : !strcmp(v, "high") ? DSE5400_DEBLUR_HIGH : -1;
}

static void report_deblur(const char *what, const dse5400_deblur_info *di)
{
    if (di->applied)
        fprintf(stderr, "%s: camera blur %.1f px, removed %.1f-%.1f px across the frame\n", what, di->sigma,
                di->sigma_min, di->sigma_max);
    else if (di->measured >= 3)
        fprintf(stderr, "%s: sharp (camera blur %.1f px), unchanged\n", what, di->sigma);
    else
        fprintf(stderr, "%s: too few edges to measure the blur, unchanged\n", what);
}

static void to_8bit(dse5400_image *im)
{
    const size_t n = (size_t)im->width * (size_t)im->height * (size_t)im->channels;
    uint8_t *d = im->data;
    for (size_t i = 0; i < n; i++) {
        float v = im->bits == 32 ? ((float *)im->data)[i] : ((uint16_t *)im->data)[i] / 65535.0f;
        v = v < 0 ? 0 : v > 1 ? 1 : v;
        d[i] = (uint8_t)(v * 255 + 0.5f);
    }
    im->bits = 8;
    im->stride = (size_t)im->width * (size_t)im->channels;
}

static int parse_experimental(const char *arg, scan_opts *o)
{
    char b[256];
    snprintf(b, sizeof b, "%s", arg);
    for (char *t = strtok(b, ","); t; t = strtok(NULL, ",")) {
        if (!strcmp(t, "sharpen")) o->x_sharpen = 1;
        else if (!strcmp(t, "denoise") || !strcmp(t, "denoise-low")) o->x_denoise = DSE5400_DENOISE_LOW;
        else if (!strcmp(t, "denoise-high")) o->x_denoise = DSE5400_DENOISE_HIGH;
        else if (!strcmp(t, "off")) o->x_sharpen = o->x_denoise = 0;
        else return -1;
    }
    return 0;
}

static int experimental_params(const scan_opts *o, const dse5400_scan_params *p, dse5400_enhance_params *ep,
                               dse5400_mtf_profile *mtf, dse5400_noise_profile *np)
{
    if (p->preview || !(o->x_sharpen || o->x_denoise)) return 0;
    char path[PATH_MAX];
    memset(ep, 0, sizeof *ep);
    memset(mtf, 0, sizeof *mtf);
    memset(np, 0, sizeof *np);
    if (o->x_sharpen) {
        const int multi = p->multi_sample > 1;
        if (!dse5400_mtf_read(support_path(multi ? "scanner-mtf-multi.conf" : "scanner-mtf-1x.conf", path, sizeof path), mtf))
            ep->strength = 1;
        else if (!dse5400_mtf_default(multi, mtf) && mtf->valid)
            ep->strength = 0.7;
        if (!mtf->valid)
            fprintf(stderr, "dse5400: experimental sharpen not calibrated for Elite 5400 yet (run 'research mtf')\n");
        else if (p->dpi != mtf->dpi)
            fprintf(stderr, "dse5400: experimental sharpen works at %d dpi only (not sharpened)\n", mtf->dpi);
        else { ep->sharpen = 1; ep->mtf = mtf; }
    }
    if (o->x_denoise) {
        ep->denoise = o->x_denoise;
        if (!dse5400_noise_read(support_path("scanner-noise.conf", path, sizeof path), np))
            ep->noise = np;
        else if (!dse5400_noise_default(np) && np->valid)
            ep->noise = np;
    }
    ep->samples = p->multi_sample;
    ep->hdr = o->hdr_ev > 0;
    return ep->sharpen || ep->denoise;
}

static void report_experimental(const dse5400_enhance_params *ep, const dse5400_enhance_info *ei)
{
    if (g_verbose < 1) return;
    fprintf(stderr, "experimental:");
    if (ei->sharpened)
        fprintf(stderr, " scanner MTF compensated (boost up to %.1fx);", ei->gain_max);
    if (ep->denoise)
        fprintf(stderr, " denoise %s (sensor %s, grain profiled from %.0f%% of the frame);",
                ep->denoise == DSE5400_DENOISE_HIGH ? "high" : "low",
                ep->noise ? "profiled" : "unprofiled",
                100 * ei->flat_share);
    fputc('\n', stderr);
}

static int parse_scan_opts(int argc, char **argv, scan_opts *o)
{
    enum {
        OPT_GD = 1000,
        OPT_IR,
        OPT_IR_CAP_ONLY,
        OPT_SAVE_IR,
        OPT_SAVE_MASK,
        OPT_RGBI,
        OPT_NO_SILVER_GUARD,
    };
    static const struct option lo[] = {
        { "frame", 1, 0, 'f' }, { "dpi", 1, 0, 'd' }, { "bits", 1, 0, 'b' }, { "film", 1, 0, 'F' },
        { "exposure", 1, 0, 'e' }, { "ev", 1, 0, 'E' }, { "focus", 1, 0, 'c' }, { "area", 1, 0, 'a' },
        { "samples", 1, 0, 's' }, { "invert", 0, 0, 'i' }, { "raw", 0, 0, 'r' }, { "flip-x", 0, 0, 'X' },
        { "flip-y", 0, 0, 'Y' }, { "rotate", 1, 0, 'R' }, { "output", 1, 0, 'o' }, { "minolta", 0, 0, 'M' },
        { "format", 1, 0, 'T' }, { "hdr", 2, 0, 'H' }, { "dng-bits", 1, 0, 'B' }, { "af", 1, 0, 'A' },
        { "frames", 1, 0, 'N' }, { "deblur", 1, 0, 'D' }, { "experimental", 1, 0, 'x' },
        { "diffuser", 1, 0, OPT_GD }, { "gd", 1, 0, OPT_GD },
        { "ir", 1, 0, OPT_IR }, { "ir-capture-only", 0, 0, OPT_IR_CAP_ONLY },
        { "save-ir", 2, 0, OPT_SAVE_IR }, { "save-mask", 1, 0, OPT_SAVE_MASK },
        { "rgbi", 0, 0, OPT_RGBI }, { "no-silver-guard", 0, 0, OPT_NO_SILVER_GUARD },
        { 0, 0, 0, 0 },
    };
    optind = 1;
    int c;
    while ((c = getopt_long(argc, argv, "o:", lo, NULL)) != -1) {
        switch (c) {
        case 'f': o->p.frame = atoi(optarg); break;
        case 'd': o->p.dpi = atoi(optarg); break;
        case 'b': o->p.bits = atoi(optarg); break;
        case 'F': if (parse_film(optarg, &o->p.film)) { fprintf(stderr, "bad film type %s\n", optarg); return -1; } break;
        case 'e': {
            double r, g, b;
            int n = sscanf(optarg, "%lf,%lf,%lf", &r, &g, &b);
            if (n == 1) g = b = r;
            else if (n != 3) { fprintf(stderr, "bad exposure %s\n", optarg); return -1; }
            o->p.exposure[0] = r; o->p.exposure[1] = g; o->p.exposure[2] = b;
            break;
        }
        case 'E': o->ev = atof(optarg); break;
        case 'c':
            if (!strcmp(optarg, "auto")) {
                o->p.focus = DSE5400_FOCUS_AUTO;
                o->p.manual_focus_keep = 0;
            } else if (!strcmp(optarg, "keep")) {
                o->p.focus = DSE5400_FOCUS_KEEP;
                o->p.manual_focus_keep = 1;
            } else {
                o->p.focus = atoi(optarg);
                o->p.manual_focus_keep = 0;
            }
            break;
        case 'a':
            if (sscanf(optarg, "%d,%d,%d,%d", &o->p.x, &o->p.y, &o->p.w, &o->p.h) != 4) {
                fprintf(stderr, "bad area %s\n", optarg);
                return -1;
            }
            break;
        case 's': o->p.multi_sample = atoi(optarg); break;
        case 'i': o->invert = 1; break;
        case 'r': o->p.raw = 1; o->raw_explicit = 1; break;
        case 'X': o->fx = 1; break;
        case 'Y': o->fy = 1; break;
        case 'R': o->rot = atoi(optarg); break;
        case 'o': o->out = optarg; break;
        case 'M': o->minolta_explicit = 1; break;
        case 'T':
            if (!strcmp(optarg, "dng")) o->dng = 1;
            else if (!strcmp(optarg, "tiff")) o->dng = 0;
            else { fprintf(stderr, "bad format %s (tiff or dng)\n", optarg); return -1; }
            break;
        case 'H':
            o->hdr_ev = optarg ? atof(optarg) : 2.0;
            if (!(o->hdr_ev > 0 && o->hdr_ev <= 6)) { fprintf(stderr, "bad HDR stops %s\n", optarg); return -1; }
            break;
        case 'B':
            if (!strcmp(optarg, "half")) o->dng_bits = 0;
            else if (!strcmp(optarg, "32") || !strcmp(optarg, "16")) o->dng_bits = atoi(optarg);
            else { fprintf(stderr, "bad DNG sample size %s (half, 32 or 16)\n", optarg); return -1; }
            break;
        case 'A':
            if (!strcmp(optarg, "fast")) o->p.af_mode = DSE5400_AF_FAST;
            else if (!strcmp(optarg, "classic")) o->p.af_mode = DSE5400_AF_CLASSIC;
            else { fprintf(stderr, "bad autofocus mode %s (fast or classic)\n", optarg); return -1; }
            break;
        case 'D':
            if ((o->deblur = parse_deblur(optarg)) < 0) { fprintf(stderr, "bad deblur %s (off, low or high)\n", optarg); return -1; }
            break;
        case 'x':
            if (parse_experimental(optarg, o)) {
                fprintf(stderr, "bad --experimental %s (sharpen, denoise-low, denoise-high)\n", optarg);
                return -1;
            }
            break;
        case 'N':
            o->frames = atoi(optarg);
            if (o->frames < 1 || o->frames > 6) { fprintf(stderr, "bad frame count %s (1-6)\n", optarg); return -1; }
            break;
        case OPT_GD:
            if (parse_gd(optarg, &o->p.gd_mode)) { fprintf(stderr, "bad --gd/--diffuser %s (auto, on, off)\n", optarg); return -1; }
            break;
        case OPT_IR:
            if (parse_ir(optarg, &o->p.ir_mode)) { fprintf(stderr, "bad --ir %s (off, normal, strong)\n", optarg); return -1; }
            break;
        case OPT_IR_CAP_ONLY:
            o->p.ir_capture_only = 1;
            o->p.ir_keep_raw = 1;
            break;
        case OPT_SAVE_IR:
            o->save_ir = 1;
            o->p.ir_keep_raw = 1;
            if (optarg) o->save_ir_path = optarg;
            else if (optind < argc && argv[optind][0] != '-') o->save_ir_path = argv[optind++];
            break;
        case OPT_SAVE_MASK:
            o->save_mask_path = optarg;
            break;
        case OPT_RGBI:
            o->rgbi = 1;
            o->p.ir_keep_raw = 1;
            break;
        case OPT_NO_SILVER_GUARD:
            o->p.no_silver_guard = 1;
            break;
        default: return -1;
        }
    }
    return 0;
}

static int write_gray_sidecar(const void *buf, int w, int h, int bits, int dpi, const char *path)
{
    dse5400_image side;
    memset(&side, 0, sizeof side);
    side.width = w;
    side.height = h;
    side.channels = 1;
    side.bits = bits;
    side.dpi = dpi;
    side.stride = (size_t)w * (size_t)(bits / 8);
    side.data = (uint8_t *)buf;
    return dse5400_write_tiff(&side, path);
}

static int do_scan(dse5400 *s, scan_opts *o, const char *path)
{
    dse5400_scan_params p = o->p;
    if (o->ev != 0) {
        double std[3];
        dse5400_film_default_exposure(p.film, std);
        for (int c = 0; c < 3; c++) {
            double base = p.exposure[c] > 0 ? p.exposure[c] : std[c];
            p.exposure[c] = base * pow(2.0, o->ev);
        }
    }
    if ((o->rgbi || o->save_ir) && p.ir_mode == DSE5400_IR_OFF) {
        p.ir_capture_only = 1;
        p.ir_keep_raw = 1;
    }

    const int negative = is_negative(p.film);
    const int dng = o->dng && !p.preview;
    if (o->hdr_ev > 0 && !dng) {
        fprintf(stderr, "dse5400: HDR needs raw output (--format dng)\n");
        return 1;
    }
    /* Default: Minolta processing for negative TIFFs (and negative previews);
     * Raw Linear DNG (MLTF5400p.icc) for negative DNG unless --minolta is passed. */
    const int minolta = negative && !o->raw_explicit && !o->invert &&
                        (o->minolta_explicit || !dng);
    const int invert = o->invert;
    if (dng) {
        p.raw = 1;
        p.float_out = o->dng_bits != 16 && (p.multi_sample > 1 || o->hdr_ev > 0);
    }

    dse5400_image im;
    memset(&im, 0, sizeof im);
    dse5400_minolta_info mi;
    memset(&mi, 0, sizeof mi);
    dse5400_hdr_info hi;
    memset(&hi, 0, sizeof hi);

    dse5400_enhance_params xp;
    dse5400_mtf_profile xmtf;
    dse5400_noise_profile xnp;
    const int xon = experimental_params(o, &p, &xp, &xmtf, &xnp);
    if (xon && minolta) dse5400_set_enhance(s, &xp);
    const int x8 = xon && !minolta && p.bits == 8;
    if (x8) p.bits = 16;

    int r;
    if (minolta && o->hdr_ev > 0) r = dse5400_scan_minolta_hdr(s, &p, o->hdr_ev, &im, &mi, &hi, on_progress, NULL);
    else if (o->hdr_ev > 0) r = dse5400_scan_hdr(s, &p, o->hdr_ev, &im, &hi, on_progress, NULL);
    else if (minolta && p.preview) r = dse5400_preview_minolta(s, &p, &im, &mi, on_progress, NULL);
    else if (minolta) r = dse5400_scan_minolta(s, &p, &im, &mi, on_progress, NULL);
    else r = dse5400_scan(s, &p, &im, on_progress, NULL);
    done_progress();

    if (xon && minolta) {
        dse5400_enhance_info ei;
        dse5400_enhance_result(s, &ei);
        dse5400_set_enhance(s, NULL);
        if (!r) report_experimental(&xp, &ei);
    } else if (xon && !r) {
        dse5400_enhance_info ei;
        on_progress(NULL, "experimental processing", -1);
        r = dse5400_enhance(&im, &xp, &ei);
        done_progress();
        if (r) {
            fprintf(stderr, "dse5400: experimental processing failed (%d)\n", r);
            dse5400_image_free(&im);
            return 1;
        }
        report_experimental(&xp, &ei);
        if (x8) to_8bit(&im);
    }
    if (check(r, s, p.preview ? "preview" : "scan")) return 1;

    if (minolta && g_verbose >= 1)
        fprintf(stderr, "Minolta processing: AE exposure %.3f/%.3f/%.3f, black level %d/%d/%d\n",
                mi.exposure[0], mi.exposure[1], mi.exposure[2],
                mi.black_level[0], mi.black_level[1], mi.black_level[2]);
    if (im.ir_cleaned) print_ir_stats("IR clean", &im.ir_stats);
    else if (im.ir_silver_detected && g_verbose >= 1)
        fprintf(stderr, "IR clean: silver-halide B&W film detected, cleaning skipped (use --no-silver-guard to override)\n");

    g_last_focus = im.focus;
    if (invert && !minolta) dse5400_invert_negative(&im, 1);
    if (o->deblur && !p.preview) {
        const int tone = minolta ? DSE5400_TONE_GAMMA22 : negative && !invert ? DSE5400_TONE_NEGATIVE : DSE5400_TONE_LINEAR;
        dse5400_deblur_info di;
        on_progress(NULL, "deblurring", -1);
        r = dse5400_deblur(&im, o->deblur, tone, &di);
        done_progress();
        if (r) {
            fprintf(stderr, "dse5400: deblur failed (%d)\n", r);
            dse5400_image_free(&im);
            return 1;
        }
        if (g_verbose >= 1) report_deblur("deblur", &di);
    }
    if (o->display && minolta && im.bits == 16) {
        size_t n = (size_t)im.width * (size_t)im.height * (size_t)im.channels;
        for (size_t i = 0; i < n; i++) im.data[i] = (uint8_t)(((uint16_t *)im.data)[i] >> 8);
        im.bits = 8;
        im.stride = (size_t)im.width * (size_t)im.channels;
    } else if (o->display && !dng) {
        dse5400_to_display(&im);
    }
    if (o->fx) flip_x(&im);
    if (o->fy) flip_y(&im);
    if (o->rot == 90 || o->rot == 180 || o->rot == 270) {
        if (o->rot == 180) { flip_x(&im); flip_y(&im); }
        else {
            rotate90(&im);
            if (o->rot == 270) { flip_x(&im); flip_y(&im); }
        }
    }

    const uint8_t *icc = NULL;
    size_t icc_len = 0;
    if (!dng && !o->no_profile && im.channels == 3) {
        if (p.film == DSE5400_FILM_POSITIVE_COLOR && !invert && !o->display) { icc = g_icc; icc_len = g_icc_len; }
        else if (minolta) { icc = g_icc_n; icc_len = g_icc_n_len; }
    }
    const int linear_pos = !dng && !o->no_profile && !o->display && !minolta && (invert || !negative);
    if (!icc && linear_pos) icc = linear_icc(im.channels == 1, &icc_len);
    if (!icc && !dng && !o->no_profile && minolta && im.channels == 1) icc = gray22_icc(&icc_len);

    if (o->rgbi && !dng) {
        if (!im.ir) {
            fprintf(stderr, "dse5400: --rgbi requested, but no IR plane was captured (RGBI requires color non-preview scan)\n");
            dse5400_image_free(&im);
            return 1;
        }
        r = dse5400_write_tiff_rgbi(&im, im.ir, path, icc, icc_len);
    } else if (dng) {
        const int dng_n = im.minolta && im.channels == 3;
        r = dse5400_write_dng(&im, path, o->dng_bits == 16 ? 0 : o->dng_bits == 32 ? 32 : 16,
                              dng_n ? g_icc_n : g_icc, dng_n ? g_icc_n_len : g_icc_len);
    } else {
        r = dse5400_write_tiff_icc(&im, path, icc, icc_len);
    }
    if (r != DSE5400_OK) {
        fprintf(stderr, "dse5400: cannot write %s\n", path);
        dse5400_image_free(&im);
        return 1;
    }

    if (o->save_ir && im.ir) {
        char irp[PATH_MAX];
        if (o->save_ir_path) snprintf(irp, sizeof irp, "%s", o->save_ir_path);
        else derive_sidecar_path(path, "-ir", irp, sizeof irp);
        if (write_gray_sidecar(im.ir, im.width, im.height, 16, im.dpi, irp) != DSE5400_OK)
            fprintf(stderr, "dse5400: warning: cannot write IR sidecar %s\n", irp);
        else if (g_verbose >= 1)
            fprintf(stderr, "wrote IR sidecar %s\n", irp);
    }
    if (o->save_mask_path && im.ir_mask) {
        if (write_gray_sidecar(im.ir_mask, im.width, im.height, 8, im.dpi, o->save_mask_path) != DSE5400_OK)
            fprintf(stderr, "dse5400: warning: cannot write IR mask %s\n", o->save_mask_path);
        else if (g_verbose >= 1)
            fprintf(stderr, "wrote IR mask %s\n", o->save_mask_path);
    }

    if (g_verbose >= 1) {
        const char *depth = im.bits == 8 ? "8-bit" : im.bits == 16 ? "16-bit"
                          : o->dng_bits == 32 ? "32-bit float" : o->dng_bits == 16 ? "16-bit" : "16-bit float";
        fprintf(stderr, "wrote %s: %dx%d, %s %s, %d dpi, focus %d, gd %s%s\n",
                path, im.width, im.height, depth,
                o->rgbi && !dng ? "RGBI" : im.channels == 3 ? "RGB" : "gray",
                im.dpi, im.focus, im.gd_used ? "on" : "off",
                dng ? (im.minolta ? ", Minolta DNG" : im.inverted ? ", inverted DNG" : ", raw DNG (MLTF5400p)")
                    : (minolta ? ", Minolta processing" : ""));
    }
    dse5400_image_free(&im);
    return 0;
}

/* ------------------------------------------------------------------ menu */

static int g_color;
#define C(code) (g_color ? "\033[" code "m" : "")

static int ask(const char *prompt, char *buf, size_t n)
{
    printf("%s", prompt);
    fflush(stdout);
    if (!fgets(buf, (int)n, stdin)) return -1;
    buf[strcspn(buf, "\r\n")] = 0;
    return 0;
}

static int ask_int(const char *prompt, int def, int lo, int hi)
{
    char b[64], pr[256];
    snprintf(pr, sizeof pr, "%s [%d]: ", prompt, def);
    for (;;) {
        if (ask(pr, b, sizeof b) < 0) return def;
        if (!*b) return def;
        char *e;
        long v = strtol(b, &e, 10);
        if (!*e && v >= lo && v <= hi) return (int)v;
        printf("  please enter a number from %d to %d\n", lo, hi);
    }
}

static const char *film_name(dse5400_film f)
{
    static const char *n[] = { "colour slide (positive)", "colour negative", "B&W positive", "B&W negative" };
    return n[f];
}

static void open_in_preview(const char *path)
{
#ifdef __APPLE__
    char cmd[PATH_MAX + 32];
    if (getenv("DSE5400_NO_OPEN")) { printf("  (would open %s)\n", path); return; }
    snprintf(cmd, sizeof cmd, "open -a Preview '%s'", path);
    if (system(cmd) != 0) printf("  could not open %s\n", path);
#else
    printf("  saved %s\n", path);
#endif
}

static void menu_help(void)
{
    printf("\n%sHow to use the Minolta DiMAGE Scan Elite 5400%s\n\n"
"  1. Connect the scanner via USB 2.0 and switch it on.\n"
"  2. Run Initialize (lamp warm-up + DoSetupV4 shading calibration).\n"
"  3. Insert the FH-M10 (6-frame 35 mm strip) or FH-S10 (4-slide) holder.\n"
"  4. Choose film type, Grain Dissolver (auto couples ON with color IR),\n"
"     and IR cleaning (off / normal / strong; silver B&W auto-guard enabled).\n"
"  5. Preview captures at 675 dpi; Scan captures up to 5400 dpi.\n"
"     Negatives default to Minolta processing (MLTF5400n.icc); DNG outputs\n"
"     raw linear data tagged with the MLTF5400p.icc matrix.\n\n", C("1"), C("0"));
}

static int run_menu(dse5400 *s, int fw_check)
{
    g_color = isatty(1);
    char outdir[PATH_MAX];
    const char *home = getenv("HOME");
    snprintf(outdir, sizeof outdir, "%s/Pictures/dse5400", home ? home : ".");
    scan_opts cfg;
    memset(&cfg, 0, sizeof cfg);
    dse5400_default_params(&cfg.p);
    cfg.p.dpi = DSE5400_OPTICAL_DPI;
    int initialized = 0;
    dse5400_info info;
    int have_info = dse5400_get_info(s, &info) == DSE5400_OK;
    char last[PATH_MAX + 64] = "";

    printf("\n%sDiMAGE Scan Elite 5400%s (%s)\n", C("1"), C("0"), DSE5400_VERSION);
    for (;;) {
        if (g_cancel_sig) return 128 + g_cancel_sig;
        dse5400_holder_info h;
        memset(&h, 0, sizeof h);
        int hr = dse5400_get_holder(s, &h);
        int holder_ok = hr == DSE5400_OK && h.holder != DSE5400_HOLDER_NONE && h.frames > 0;
        printf("\n  Scanner: %s  Calibrated: %s  Holder: %s\n",
               have_info ? info.product : "unknown",
               initialized ? "yes" : "no",
               holder_ok ? holder_name(h.holder) : "none");
        printf("  Film: %s  DPI: %d  IR: %d  GD: %d  DNG: %s\n",
               film_name(cfg.p.film), cfg.p.dpi, (int)cfg.p.ir_mode, (int)cfg.p.gd_mode,
               cfg.dng ? "on" : "off");
        printf("  [i] init  [p] preview  [s] scan  [a] scan-all  [f] autofocus\n"
               "  [e] eject  [x] reset  [c] film/dpi/ir/gd  [h] help  [q] quit\n");
        char b[64];
        if (ask("> ", b, sizeof b) < 0) return 0;
        mkdir_p(outdir);
        time_t now = time(NULL);
        char stamp[32];
        strftime(stamp, sizeof stamp, "%Y%m%d-%H%M%S", localtime(&now));

        switch (b[0]) {
        case 'i':
            if (!check(dse5400_initialize(s, fw_check, on_progress, NULL), s, "initialize")) {
                done_progress();
                initialized = 1;
            }
            break;
        case 'p': case 's': {
            if (!initialized && check(dse5400_initialize(s, fw_check, on_progress, NULL), s, "initialize")) break;
            initialized = 1;
            int fr = holder_ok ? ask_int("  Frame", h.current_frame > 0 ? h.current_frame : 1, 1, h.frames) : 1;
            scan_opts o = cfg;
            o.p.frame = fr;
            o.p.preview = (b[0] == 'p');
            o.display = (b[0] == 'p');
            if (b[0] == 'p') { o.p.dpi = DSE5400_PREVIEW_DPI; o.dng = 0; }
            char path[PATH_MAX + 64];
            snprintf(path, sizeof path, "%s/%s-frame%d-%s.%s", outdir,
                     b[0] == 'p' ? "preview" : "scan", fr, stamp, o.dng ? "dng" : "tiff");
            if (do_scan(s, &o, path) == 0) {
                snprintf(last, sizeof last, "%s", path);
                if (b[0] == 'p') open_in_preview(path);
            }
            break;
        }
        case 'a': {
            if (!initialized && check(dse5400_initialize(s, fw_check, on_progress, NULL), s, "initialize")) break;
            initialized = 1;
            if (!holder_ok) { printf("  No holder detected.\n"); break; }
            for (int fr = 1; fr <= h.frames; fr++) {
                scan_opts o = cfg;
                o.p.frame = fr;
                char path[PATH_MAX + 64];
                snprintf(path, sizeof path, "%s/scan-frame%d-%s.%s", outdir, fr, stamp, o.dng ? "dng" : "tiff");
                if (do_scan(s, &o, path)) break;
                snprintf(last, sizeof last, "%s", path);
            }
            break;
        }
        case 'f': {
            if (!initialized && check(dse5400_initialize(s, fw_check, on_progress, NULL), s, "initialize")) break;
            initialized = 1;
            int best = 0;
            if (!check(dse5400_autofocus(s, &cfg.p, &best, on_progress, NULL), s, "autofocus")) {
                done_progress();
                printf("  best focus: %d\n", best);
                g_last_focus = best;
            }
            break;
        }
        case 'e':
            check(dse5400_eject(s), s, "eject");
            break;
        case 'x':
            if (!check(dse5400_reset(s, 60), s, "reset")) initialized = 0;
            break;
        case 'c': {
            cfg.p.film = (dse5400_film)(ask_int("  Film (0=posi 1=nega 2=bw-posi 3=bw-nega)", (int)cfg.p.film, 0, 3));
            cfg.p.dpi = ask_int("  DPI (50..5400)", cfg.p.dpi, 50, DSE5400_OPTICAL_DPI);
            cfg.p.ir_mode = (dse5400_ir_mode)ask_int("  IR clean (0=off 1=normal 2=strong)", (int)cfg.p.ir_mode, 0, 2);
            cfg.p.gd_mode = (dse5400_gd_mode)ask_int("  Grain Dissolver (0=auto 1=off 2=on)", (int)cfg.p.gd_mode, 0, 2);
            cfg.dng = ask_int("  Output DNG (0=TIFF 1=DNG)", cfg.dng, 0, 1);
            break;
        }
        case 'o':
            if (*last) open_in_preview(last);
            break;
        case 'h': case '?':
            menu_help();
            break;
        case 'q':
            return 0;
        default:
            break;
        }
    }
}

/* ----------------------------------------------------------- subcommands */

static void serve_on_open(dse5400 *s, void *ud)
{
    (void)ud;
    dse5400_set_log(s, on_log, NULL, g_verbose);
    dse5400_set_cancel_cb(s, is_cancelled, NULL);
}

static int cmd_serve(dse5400 *s, int fw_check, int argc, char **argv)
{
    dse5400_escl_options eo;
    memset(&eo, 0, sizeof eo);
    eo.port = 8090;
    eo.film = DSE5400_FILM_POSITIVE_COLOR;
    eo.icc = g_icc;
    eo.icc_len = g_icc_len;
    eo.icc_n = g_icc_n;
    eo.icc_n_len = g_icc_n_len;
    eo.on_open = serve_on_open;
    eo.should_stop = is_cancelled;

    for (int k = 1; k < argc; k++) {
        if (!strcmp(argv[k], "--port") && k + 1 < argc) eo.port = atoi(argv[++k]);
        else if (!strcmp(argv[k], "--name") && k + 1 < argc) eo.name = argv[++k];
        else if (!strcmp(argv[k], "--local")) eo.localhost_only = 1;
        else if (!strcmp(argv[k], "--watch-button")) eo.watch_button = 1;
        else if (!strcmp(argv[k], "--button-cmd") && k + 1 < argc) eo.button_cmd = argv[++k];
        else if (!strcmp(argv[k], "--wait")) continue;
        else if (!strcmp(argv[k], "--film") && k + 1 < argc) {
            if (parse_film(argv[++k], &eo.film)) { fprintf(stderr, "bad film type\n"); return 2; }
        } else { usage(); return 2; }
    }
    if (s) {
        if (check(dse5400_initialize(s, fw_check, on_progress, NULL), s, "initialize")) return 1;
        done_progress();
    }
    return dse5400_escl_serve(s, &eo) ? 1 : 0;
}

#define AGENT_LABEL "org.dse5400.airscan"

static int cmd_service(int argc, char **argv)
{
#ifdef __APPLE__
    const char *op = argc > 1 ? argv[1] : "status";
    char dom[64], svc[128], plist[PATH_MAX], cmd[PATH_MAX + 128];
    snprintf(dom, sizeof dom, "gui/%u", (unsigned)getuid());
    snprintf(svc, sizeof svc, "%s/%s", dom, AGENT_LABEL);
    const char *home = getenv("HOME");
    snprintf(plist, sizeof plist, "%s/Library/LaunchAgents/%s.plist", home ? home : "", AGENT_LABEL);
    if (access(plist, R_OK)) snprintf(plist, sizeof plist, "/Library/LaunchAgents/%s.plist", AGENT_LABEL);
    snprintf(cmd, sizeof cmd, "/bin/launchctl print %s >/dev/null 2>&1", svc);
    int loaded = system(cmd) == 0;
    if (!strcmp(op, "status")) {
        printf("Image Capture service: %s\n", loaded ? "running" : "stopped");
        if (loaded) printf("  settings page: http://localhost:8090/\n  log: ~/Library/Logs/dse5400.log\n");
        return loaded ? 0 : 3;
    }
    if (!strcmp(op, "start")) {
        if (access(plist, R_OK)) { fprintf(stderr, "dse5400: service not installed (%s)\n", plist); return 1; }
        snprintf(cmd, sizeof cmd, "/bin/launchctl enable %s >/dev/null 2>&1", svc);
        (void)system(cmd);
        snprintf(cmd, sizeof cmd, "/bin/launchctl bootstrap %s '%s'", dom, plist);
        if (!loaded && system(cmd)) return 1;
        printf("Image Capture service started\n");
        return 0;
    }
    if (!strcmp(op, "stop")) {
        if (loaded) {
            snprintf(cmd, sizeof cmd, "/bin/launchctl bootout %s", svc);
            if (system(cmd)) return 1;
        }
        snprintf(cmd, sizeof cmd, "/bin/launchctl disable %s >/dev/null 2>&1", svc);
        (void)system(cmd);
        printf("Image Capture service stopped\n");
        return 0;
    }
    usage();
    return 2;
#else
    (void)argc; (void)argv;
    fprintf(stderr, "dse5400: launchctl service management is only available on macOS\n");
    return 1;
#endif
}

static int cmd_clean_ir(int argc, char **argv)
{
    const char *in = NULL, *out = NULL, *mask = NULL;
    dse5400_ir_mode mode = DSE5400_IR_NORMAL;
    int silver_guard = 1;
    static const char *use =
        "usage: dse5400 clean-ir IN_RGBI.tiff -o OUT.tiff [--ir normal|strong] [--save-mask mask.tiff] [--no-silver-guard]\n";

    for (int k = 1; k < argc; k++) {
        if ((!strcmp(argv[k], "-o") || !strcmp(argv[k], "--output")) && k + 1 < argc) out = argv[++k];
        else if (!strcmp(argv[k], "--ir") && k + 1 < argc) {
            if (parse_ir(argv[++k], &mode) || mode == DSE5400_IR_OFF) {
                fprintf(stderr, "dse5400: clean-ir needs --ir normal or strong\n");
                return 2;
            }
        } else if (!strcmp(argv[k], "--save-mask") && k + 1 < argc) mask = argv[++k];
        else if (!strcmp(argv[k], "--no-silver-guard")) silver_guard = 0;
        else if (argv[k][0] != '-' && !in) in = argv[k];
        else { fputs(use, stderr); return 2; }
    }
    if (!in || !out) { fputs(use, stderr); return 2; }

    dse5400_ir_reg_stats st;
    memset(&st, 0, sizeof st);
    char err[256] = "";
    int r = dse5400_ir_clean_tiff(in, out, mode, silver_guard, mask, &st, err, sizeof err);
    if (r != DSE5400_OK) {
        fprintf(stderr, "dse5400: clean-ir failed: %s\n", err[0] ? err : dse5400_strerror(r));
        return 1;
    }
    print_ir_stats("clean-ir", &st);
    fprintf(stderr, "wrote %s%s%s\n", out, mask ? " and mask " : "", mask ? mask : "");
    return 0;
}

static int cmd_watch_button(int argc, char **argv, int use_sim, const char *fw)
{
    int once = 0;
    int interval_ms = 500;
    const char *exec_cmd = NULL;

    for (int k = 1; k < argc; k++) {
        if (!strcmp(argv[k], "--once")) once = 1;
        else if (!strcmp(argv[k], "--sim")) use_sim = 1;
        else if (!strcmp(argv[k], "--interval-ms") && k + 1 < argc) {
            interval_ms = atoi(argv[++k]);
            if (interval_ms < 50) interval_ms = 50;
        } else if (!strcmp(argv[k], "--exec") && k + 1 < argc) exec_cmd = argv[++k];
        else {
            fprintf(stderr, "usage: dse5400 watch-button [--once] [--interval-ms N] [--exec <cmd>] [--sim]\n");
            return 2;
        }
    }

    int busy_logged = 0;
    while (!g_cancel_sig) {
        dse5400 *s = NULL;
        char err[256] = "";
        int rc;
        if (use_sim) {
            dse5400_transport *t = dse5400_sim_open(fw, err, sizeof err);
            rc = (t && dse5400_open_transport(&s, t) == DSE5400_OK) ? DSE5400_OK : DSE5400_ERR_IO;
        } else {
            rc = dse5400_open_usb_nb(&s, err, sizeof err);
        }
        if (rc == DSE5400_ERR_BUSY) {
            if (!busy_logged && g_verbose >= 1) {
                fprintf(stderr, "dse5400: scanner busy (usb.lock held); waiting\n");
                busy_logged = 1;
            }
            usleep((useconds_t)interval_ms * 1000u);
            if (once) return 0;
            continue;
        }
        if (rc != DSE5400_OK) {
            if (g_verbose >= 1) fprintf(stderr, "dse5400: watch-button: %s\n", err[0] ? err : dse5400_strerror(rc));
            if (once) return 1;
            usleep((useconds_t)interval_ms * 1000u);
            continue;
        }
        busy_logged = 0;
        dse5400_set_log(s, on_log, NULL, g_verbose);
        dse5400_set_cancel_cb(s, is_cancelled, NULL);

        int pressed = 0;
        rc = dse5400_read_button(s, &pressed);
        dse5400_close(s);

        if (rc == DSE5400_OK && pressed) {
            printf("Quick Scan button pressed\n");
            fflush(stdout);
            if (exec_cmd) {
                int sr = system(exec_cmd);
                if (sr != 0 && g_verbose >= 1)
                    fprintf(stderr, "dse5400: button command exited with %d\n", sr);
            }
            if (once) return 0;
        } else if (rc != DSE5400_OK && once) {
            fprintf(stderr, "dse5400: READ 0xA1 failed: %s\n", dse5400_strerror(rc));
            return 1;
        } else if (once) {
            printf("Quick Scan button idle\n");
            fflush(stdout);
            return 0;
        }
        usleep((useconds_t)interval_ms * 1000u);
    }
    return 128 + g_cancel_sig;
}

static void print_bank_stats(const char *label, const uint16_t bank[SHD_CH][SHD_W])
{
    uint32_t mn[SHD_CH], mx[SHD_CH];
    double avg[SHD_CH];
    for (int c = 0; c < SHD_CH; c++) {
        mn[c] = 65535;
        mx[c] = 0;
        double sum = 0.0;
        for (int i = 0; i < SHD_W; i++) {
            uint16_t v = bank[c][i];
            if (v < mn[c]) mn[c] = v;
            if (v > mx[c]) mx[c] = v;
            sum += v;
        }
        avg[c] = sum / (double)SHD_W;
    }
    printf("  %-18s R:%5u/%7.1f/%5u  G:%5u/%7.1f/%5u  B:%5u/%7.1f/%5u  IR:%5u/%7.1f/%5u\n",
           label,
           mn[0], avg[0], mx[0],
           mn[1], avg[1], mx[1],
           mn[2], avg[2], mx[2],
           mn[3], avg[3], mx[3]);
}

static int confirm_prompt(const char *msg)
{
    char b[32];
    printf("%s [y/N]: ", msg);
    fflush(stdout);
    if (!fgets(b, sizeof b, stdin)) return 0;
    return b[0] == 'y' || b[0] == 'Y';
}

static int cmd_probe(dse5400 *s, int fw_check, int argc, char **argv)
{
    int stage = 1;
    int yes = 0;
    const char *log_path = NULL;
    const char *out_path = NULL;
    const char *mask_path = NULL;
    int rgbi = 0;
    int ax = 0, ay = 0, aw = 0, ah = 0;
    int have_area = 0;

    for (int k = 1; k < argc; k++) {
        if (!strcmp(argv[k], "--stage") && k + 1 < argc) stage = atoi(argv[++k]);
        else if (!strcmp(argv[k], "--yes") || !strcmp(argv[k], "-y")) yes = 1;
        else if (!strcmp(argv[k], "--log") && k + 1 < argc) log_path = argv[++k];
        else if ((!strcmp(argv[k], "-o") || !strcmp(argv[k], "--output")) && k + 1 < argc) out_path = argv[++k];
        else if (!strcmp(argv[k], "--save-mask") && k + 1 < argc) mask_path = argv[++k];
        else if (!strcmp(argv[k], "--rgbi")) rgbi = 1;
        else if (!strcmp(argv[k], "--area") && k + 1 < argc) {
            if (sscanf(argv[++k], "%d,%d,%d,%d", &ax, &ay, &aw, &ah) != 4) {
                fprintf(stderr, "dse5400: bad --area\n");
                return 2;
            }
            have_area = 1;
        } else if (!strcmp(argv[k], "--sim")) continue; /* handled in main */
        else {
            fprintf(stderr, "usage: dse5400 probe [--stage 1..5] [--yes] [--sim] [--log trace.log] [-o out.tiff] [--area x,y,w,h] [--rgbi] [--save-mask mask.tiff]\n");
            return 2;
        }
    }
    if (stage < 1 || stage > 5) {
        fprintf(stderr, "dse5400: --stage must be 1..5\n");
        return 2;
    }

    if (log_path) {
        g_trace_log = fopen(log_path, "w");
        if (!g_trace_log) { perror(log_path); return 1; }
        dse5400_set_log(s, on_log, NULL, g_verbose < 3 ? 3 : g_verbose);
    }

    int rc = 0;
    if (stage == 1) {
        printf("== Probe Stage 1: Read-only diagnostics (zero motion) ==\n");
        dse5400_info in;
        if (check(dse5400_get_info(s, &in), s, "INQUIRY")) { rc = 1; goto done; }
        printf("Vendor/Product/Rev : %s / %s / %s\n", in.vendor, in.product, in.revision);
        printf("Optical DPI        : %d (%dx%d)\n", in.optical_dpi, in.max_pixels, in.max_lines);
        printf("FW update flagged  : %s (opt-in only)\n", in.firmware_needs_update ? "yes" : "no");

        dse5400_holder_info h;
        int hr = dse5400_get_holder(s, &h);
        if (hr == DSE5400_OK || hr == DSE5400_ERR_NO_HOLDER)
            printf("Holder (READ 0x87) : %s (raw=%d, frames=%d, cur=%d)\n",
                   holder_name(h.holder), h.raw_type, h.frames, h.current_frame);
        else
            printf("Holder (READ 0x87) : error %s\n", dse5400_strerror(hr));

        uint8_t fmt[CAL_FMT_LEN];
        memset(fmt, 0, sizeof fmt);
        if (av_read(s, DT_CALIB_FORMAT, CAL_FMT_LEN, fmt)) {
            printf("Cal fmt (READ 0x60): %d bytes, lines=%u, bytes_per_line=%u\n",
                   CAL_FMT_LEN, (unsigned)le16(fmt + 0x0a), (unsigned)le16(fmt + 0x08));
        } else {
            printf("Cal fmt (READ 0x60): error 0x%02x\n", dse5400_last_error(s));
        }

        uint8_t light = 0;
        if (av_read(s, DT_LIGHT_STATUS, 1, &light))
            printf("Light (READ 0xA0)  : 0x%02x\n", light);
        else
            printf("Light (READ 0xA0)  : error 0x%02x\n", dse5400_last_error(s));

        int pressed = 0;
        if (dse5400_read_button(s, &pressed) == DSE5400_OK)
            printf("Button (READ 0xA1) : %s\n", pressed ? "PRESSED (cleared)" : "idle");
        else
            printf("Button (READ 0xA1) : error 0x%02x\n", dse5400_last_error(s));
    } else if (stage == 2) {
        /* Audit Fix #12: prompt before moving focus motor, clamp to +/-DSE5400_FOCUS_NUDGE_MAX */
        printf("== Probe Stage 2: Home and clamped focus nudge (+/-%d max) ==\n", DSE5400_FOCUS_NUDGE_MAX);
        if (!yes && !confirm_prompt("This will move the carriage home and nudge the focus motor by +5/-5 steps. Continue?")) {
            fprintf(stderr, "dse5400: probe stage 2 aborted by user\n");
            rc = 1;
            goto done;
        }
        if (check(dse5400_home(s), s, "home")) { rc = 1; goto done; }
        int pos = 0;
        if (check(dse5400_focus_nudge(s, 5, &pos), s, "focus_nudge +5")) { rc = 1; goto done; }
        printf("Focus nudged +5 -> %d\n", pos);
        if (check(dse5400_focus_nudge(s, -5, &pos), s, "focus_nudge -5")) { rc = 1; goto done; }
        printf("Focus nudged -5 -> %d\n", pos);
        if (check(dse5400_home(s), s, "home restore")) { rc = 1; goto done; }
        printf("Stage 2 OK\n");
    } else if (stage == 3) {
        printf("== Probe Stage 3: Lamp warm-up + DoSetupV4 shading calibration ==\n");
        if (check(dse5400_initialize(s, fw_check, on_progress, NULL), s, "initialize")) { rc = 1; goto done; }
        done_progress();
        printf("Shading banks (min/avg/max across %d pixels):\n", SHD_W);
        print_bank_stats("dark  Normal", s->dark);
        print_bank_stats("white Normal", s->white);
        print_bank_stats("dark  DblClk", s->dark_dblclk);
        print_bank_stats("white DblClk", s->white_dblclk);
        print_bank_stats("dark  Diffuser", s->dark_diffuser);
        print_bank_stats("white Diffuser", s->white_diffuser);
        printf("Stage 3 OK\n");
    } else if (stage == 4) {
        printf("== Probe Stage 4: GD toggle + Button + 675 dpi preview ==\n");
        if (check(dse5400_initialize(s, fw_check, on_progress, NULL), s, "initialize")) { rc = 1; goto done; }
        done_progress();
        int pressed = 0;
        if (dse5400_read_button(s, &pressed) == DSE5400_OK)
            printf("Button (READ 0xA1): %s\n", pressed ? "PRESSED (cleared)" : "idle");

        /* Test GD off vs GD on with tiny preview / 675 dpi scan */
        scan_opts o;
        memset(&o, 0, sizeof o);
        dse5400_default_params(&o.p);
        o.p.preview = 1;
        o.p.dpi = DSE5400_PREVIEW_DPI;
        o.p.gd_mode = DSE5400_GD_ON;
        o.p.focus = 0;
        dse5400_image im;
        memset(&im, 0, sizeof im);
        if (check(dse5400_scan(s, &o.p, &im, on_progress, NULL), s, "preview (GD on)")) { rc = 1; goto done; }
        done_progress();
        printf("Preview 675 dpi: %dx%d, gd_used=%d\n", im.width, im.height, im.gd_used);
        if (out_path) {
            if (dse5400_write_tiff(&im, out_path) != DSE5400_OK) {
                fprintf(stderr, "dse5400: cannot write %s\n", out_path);
                dse5400_image_free(&im);
                rc = 1;
                goto done;
            }
            printf("Wrote %s\n", out_path);
        }
        dse5400_image_free(&im);
        printf("Stage 4 OK\n");
    } else if (stage == 5) {
        printf("== Probe Stage 5: 5400 dpi RGB+IR+GD capture & IR registration stats ==\n");
        if (check(dse5400_initialize(s, fw_check, on_progress, NULL), s, "initialize")) { rc = 1; goto done; }
        done_progress();
        dse5400_scan_params p;
        dse5400_default_params(&p);
        p.dpi = DSE5400_OPTICAL_DPI;
        p.film = DSE5400_FILM_POSITIVE_COLOR;
        p.gd_mode = DSE5400_GD_AUTO;
        p.ir_mode = DSE5400_IR_NORMAL;
        p.ir_keep_raw = rgbi;
        p.focus = 0;
        if (have_area) {
            p.x = ax; p.y = ay; p.w = aw; p.h = ah;
        }
        dse5400_image im;
        memset(&im, 0, sizeof im);
        if (check(dse5400_scan(s, &p, &im, on_progress, NULL), s, "stage 5 scan")) { rc = 1; goto done; }
        done_progress();
        printf("Captured %dx%d @ %d dpi, gd_used=%d, ir_cleaned=%d, silver_detected=%d\n",
               im.width, im.height, im.dpi, im.gd_used, im.ir_cleaned, im.ir_silver_detected);
        print_ir_stats("IR registration", &im.ir_stats);
        if (out_path) {
            int wr = (rgbi && im.ir)
                ? dse5400_write_tiff_rgbi(&im, im.ir, out_path, g_icc, g_icc_len)
                : dse5400_write_tiff_icc(&im, out_path, g_icc, g_icc_len);
            if (wr != DSE5400_OK) {
                fprintf(stderr, "dse5400: cannot write %s\n", out_path);
                dse5400_image_free(&im);
                rc = 1;
                goto done;
            }
            printf("Wrote %s\n", out_path);
        }
        if (mask_path && im.ir_mask) {
            if (write_gray_sidecar(im.ir_mask, im.width, im.height, 8, im.dpi, mask_path) == DSE5400_OK)
                printf("Wrote IR mask %s\n", mask_path);
        }
        dse5400_image_free(&im);
        printf("Stage 5 OK\n");
    }

done:
    if (g_trace_log) { fclose(g_trace_log); g_trace_log = NULL; }
    return rc;
}

static int read_scan(const char *path, dse5400_image *im)
{
    int r = dse5400_read_dng(path, im);
    return r == DSE5400_ERR_PARAM ? dse5400_read_tiff(path, im) : r;
}

static int cmd_mtf(int argc, char **argv)
{
    if (argc != 2 || argv[1][0] == '-') { usage(); return 2; }
    dse5400_image im;
    if (read_scan(argv[1], &im)) { fprintf(stderr, "dse5400: cannot read %s\n", argv[1]); return 1; }
    printf("%s: %dx%d, %d dpi\n", argv[1], im.width, im.height, im.dpi);
    dse5400_mtf_profile pr;
    int r = dse5400_measure_edge_mtf(&im, &pr, stdout);
    dse5400_image_free(&im);
    if (r) { fprintf(stderr, "dse5400: no usable slanted edge in %s\n", argv[1]); return 1; }
    return 0;
}

static int cmd_deblur(int argc, char **argv)
{
    static const struct option lo[] = {
        { "level", 1, 0, 'l' }, { "film", 1, 0, 'F' }, { "output", 1, 0, 'o' }, { 0, 0, 0, 0 },
    };
    int level = DSE5400_DEBLUR_HIGH, tone = -1, c;
    const char *out = NULL;
    dse5400_film film;
    optind = 1;
    while ((c = getopt_long(argc, argv, "o:", lo, NULL)) != -1) {
        switch (c) {
        case 'l':
            level = parse_deblur(optarg);
            if (level <= 0) { fprintf(stderr, "bad deblur level %s (low or high)\n", optarg); return 2; }
            break;
        case 'F':
            if (parse_film(optarg, &film)) { fprintf(stderr, "bad film type %s\n", optarg); return 2; }
            tone = is_negative(film) ? DSE5400_TONE_NEGATIVE : DSE5400_TONE_LINEAR;
            break;
        case 'o': out = optarg; break;
        default: usage(); return 2;
        }
    }
    if (optind >= argc || (out && argc - optind > 1)) { usage(); return 2; }
    int rc = 0;
    for (int i = optind; i < argc; i++) {
        dse5400_deblur_info di;
        int r = dse5400_deblur_dng(argv[i], out ? out : argv[i], level, tone, &di);
        if (r == DSE5400_ERR_PARAM && tone < 0)
            fprintf(stderr, "dse5400: %s: raw scan; specify --film slide|nega|...\n", argv[i]);
        else if (r) fprintf(stderr, "dse5400: %s: deblur failed (%d)\n", argv[i], r);
        else report_deblur(argv[i], &di);
        rc |= r != 0;
    }
    return rc;
}

static int cmd_convert(int argc, char **argv)
{
    const char *in = NULL, *out = NULL;
    dse5400_film film = DSE5400_FILM_NEGATIVE_BW;
    double ex[3] = { 0, 0, 0 };
    int bits = 16;
    static const char *use = "usage: dse5400 convert IN.tiff -o OUT.tiff --film bw-nega|nega [--scan-exposure f]\n";
    for (int k = 1; k < argc; k++) {
        if (!strcmp(argv[k], "-o") && k + 1 < argc) out = argv[++k];
        else if (!strcmp(argv[k], "--film") && k + 1 < argc) {
            if (parse_film(argv[++k], &film) || (film != DSE5400_FILM_NEGATIVE_BW && film != DSE5400_FILM_NEGATIVE_COLOR)) {
                fprintf(stderr, "dse5400: convert needs --film nega or bw-nega\n");
                return 2;
            }
        } else if (!strcmp(argv[k], "--scan-exposure") && k + 1 < argc) {
            int n = sscanf(argv[++k], "%lf,%lf,%lf", &ex[0], &ex[1], &ex[2]);
            if (n == 1) ex[1] = ex[2] = ex[0];
            else if (n != 3) { fprintf(stderr, "bad --scan-exposure\n"); return 2; }
        } else if (!strcmp(argv[k], "--bits") && k + 1 < argc) bits = atoi(argv[++k]);
        else if (argv[k][0] != '-' && !in) in = argv[k];
        else { fputs(use, stderr); return 2; }
    }
    if (!in || !out) { fputs(use, stderr); return 2; }
    if (!(ex[0] > 0)) {
        dse5400_film_default_exposure(film, ex);
        fprintf(stderr, "assuming standard exposure %.3f/%.3f/%.3f (--scan-exposure to override)\n",
                ex[0], ex[1], ex[2]);
    }
    dse5400_image src, dst;
    memset(&src, 0, sizeof src);
    memset(&dst, 0, sizeof dst);
    int r = dse5400_read_tiff(in, &src);
    if (r) { fprintf(stderr, "dse5400: cannot read %s (uncompressed 16-bit TIFF needed)\n", in); return 1; }
    if (src.bits != 16) { fprintf(stderr, "dse5400: %s is not a 16-bit (raw) scan\n", in); dse5400_image_free(&src); return 1; }
    if (!src.dpi) src.dpi = DSE5400_OPTICAL_DPI;
    dse5400_minolta_info info;
    r = dse5400_minolta_convert(&src, film, ex, &dst, &info);
    dse5400_image_free(&src);
    if (r == DSE5400_ERR_IO) { fprintf(stderr, "dse5400: no calibration cache: run 'dse5400 init' first\n"); return 1; }
    if (r) { fprintf(stderr, "dse5400: conversion failed: %s\n", dse5400_strerror(r)); return 1; }
    if (bits == 8) {
        size_t n = (size_t)dst.width * (size_t)dst.height * (size_t)dst.channels;
        for (size_t i = 0; i < n; i++) dst.data[i] = (uint8_t)(((uint16_t *)dst.data)[i] >> 8);
        dst.bits = 8;
        dst.stride = (size_t)dst.width * (size_t)dst.channels;
    }
    size_t icc_len = 0;
    const uint8_t *icc = (g_icc_n && dst.channels == 3) ? g_icc_n
                       : (dst.channels == 1) ? gray22_icc(&icc_len) : NULL;
    if (icc == g_icc_n) icc_len = g_icc_n_len;
    r = dse5400_write_tiff_icc(&dst, out, icc, icc_len);
    fprintf(stderr, "wrote %s: %dx%d %d-bit %s, Minolta AE exposure %.3f/%.3f/%.3f, black level %d/%d/%d\n",
            out, dst.width, dst.height, dst.bits, dst.channels == 3 ? "RGB" : "gray",
            info.exposure[0], info.exposure[1], info.exposure[2],
            info.black_level[0], info.black_level[1], info.black_level[2]);
    dse5400_image_free(&dst);
    return r ? 1 : 0;
}

int main(int argc, char **argv)
{
    install_signal_handlers();

    int use_sim = 0, fw_check = 0, no_profile = 0;
    const char *profile = NULL;
    const char *fw = NULL;
    int i = 1;
    for (; i < argc && argv[i][0] == '-'; i++) {
        if (!strcmp(argv[i], "--sim")) use_sim = 1;
        else if (!strcmp(argv[i], "--no-firmware-check")) fw_check = 0;
        else if (!strcmp(argv[i], "--firmware-update")) fw_check = 1;
        else if (!strcmp(argv[i], "--firmware") && i + 1 < argc) fw = argv[++i];
        else if (!strcmp(argv[i], "--profile") && i + 1 < argc) profile = argv[++i];
        else if (!strcmp(argv[i], "--no-profile")) no_profile = 1;
        else if (!strncmp(argv[i], "-v", 2)) g_verbose += (int)strlen(argv[i]) - 1;
        else if (!strcmp(argv[i], "-q")) g_verbose = 0;
        else if (!strcmp(argv[i], "-h") || !strcmp(argv[i], "--help")) { usage(); return 0; }
        else if (!strcmp(argv[i], "--version")) { printf("dse5400 %s (%s)\n", DSE5400_VERSION, DSE5400_COMMIT); return 0; }
        else { fprintf(stderr, "unknown option %s\n", argv[i]); usage(); return 2; }
    }
    const char *cmd = i < argc ? argv[i] : "menu";
    if (i >= argc && !isatty(0)) { usage(); return 2; }
    int cargc = i < argc ? argc - i : 0;
    char **cargv = argv + i;
    g_progress_tty = isatty(2);

    {
        char sp[PATH_MAX];
        dse5400_support_path("", sp, sizeof sp);
    }
    if (!fw) fw = find_firmware(argv[0]);
    if (!no_profile) load_profile(argv[0], profile);

    if (!strcmp(cmd, "convert")) return cmd_convert(cargc, cargv);
    if (!strcmp(cmd, "deblur")) return cmd_deblur(cargc, cargv);
    if (!strcmp(cmd, "mtf")) return cmd_mtf(cargc, cargv);
    if (!strcmp(cmd, "clean-ir")) return cmd_clean_ir(cargc, cargv);
    if (!strcmp(cmd, "service")) return cmd_service(cargc, cargv);
    if (!strcmp(cmd, "watch-button")) return cmd_watch_button(cargc, cargv, use_sim, fw);
    if (!strcmp(cmd, "serve") && !use_sim) return cmd_serve(NULL, fw_check, cargc, cargv);

    /* Allow --sim placed after 'probe' too */
    if (!strcmp(cmd, "probe")) {
        for (int k = 1; k < cargc; k++)
            if (!strcmp(cargv[k], "--sim")) use_sim = 1;
    }

    char err[256] = "";
    dse5400 *s = NULL;
    int wait = !strcmp(cmd, "menu");
    for (int k = 1; k < cargc; k++) if (!strcmp(cargv[k], "--wait")) wait = 1;
    if (use_sim) {
        dse5400_transport *t = dse5400_sim_open(fw, err, sizeof err);
        if (!t || dse5400_open_transport(&s, t)) { fprintf(stderr, "dse5400: %s\n", err); return 1; }
    } else {
        int said = 0;
        while (dse5400_open_usb(&s, err, sizeof err)) {
            if (g_cancel_sig) return 128 + g_cancel_sig;
            if (!wait) { fprintf(stderr, "dse5400: %s\n", err); return 1; }
            if (!said++) fprintf(stderr, "dse5400: waiting for the scanner (%s)\n", err);
            sleep(5);
        }
    }
    dse5400_set_log(s, on_log, NULL, g_verbose);
    dse5400_set_cancel_cb(s, is_cancelled, NULL);
    if (fw) dse5400_set_firmware_path(s, fw);

    int rc = 0;
    if (!strcmp(cmd, "menu")) {
        rc = run_menu(s, fw_check);
    } else if (!strcmp(cmd, "info")) {
        dse5400_info in;
        if (check(dse5400_get_info(s, &in), s, "inquiry")) rc = 1;
        else {
            printf("vendor      %s\nproduct     %s\nfirmware    %s\noptical     %d dpi\nmax area    %d x %d px\n",
                   in.vendor, in.product, in.revision, in.optical_dpi, in.max_pixels, in.max_lines);
            dse5400_holder_info h;
            if (dse5400_get_holder(s, &h) == DSE5400_OK || h.raw_type == 0xff) {
                printf("holder      %s (type %d, %d frames, at frame %d)\n",
                       holder_name(h.holder), h.raw_type, h.frames, h.current_frame);
            }
            if (g_verbose >= 2) {
                printf("inquiry    ");
                for (int k = 0; k < 96; k++) printf("%s%02x", k % 16 ? " " : "\n  ", in.inquiry[k]);
                printf("\n");
            }
        }
    } else if (!strcmp(cmd, "holder")) {
        dse5400_holder_info h;
        int r = dse5400_get_holder(s, &h);
        if (r && r != DSE5400_ERR_NO_HOLDER) rc = check(r, s, "holder");
        else printf("%s, %d frames, current %d\n", holder_name(h.holder), h.frames, h.current_frame);
    } else if (!strcmp(cmd, "init")) {
        rc = check(dse5400_initialize(s, fw_check, on_progress, NULL), s, "initialize");
        done_progress();
        if (!rc) fprintf(stderr, "scanner ready\n");
    } else if (!strcmp(cmd, "frame") && cargc > 1) {
        rc = check(dse5400_initialize(s, fw_check, on_progress, NULL), s, "initialize") ||
             check(dse5400_select_frame(s, atoi(cargv[1])), s, "frame");
    } else if (!strcmp(cmd, "eject")) {
        rc = check(dse5400_eject(s), s, "eject");
    } else if (!strcmp(cmd, "reset")) {
        fprintf(stderr, "resetting the scanner...\n");
        rc = check(dse5400_reset(s, 60), s, "reset");
        if (!rc) {
            dse5400_holder_info h;
            dse5400_get_holder(s, &h);
            fprintf(stderr, "scanner ready (holder: %s). Run init next.\n", holder_name(h.holder));
        }
    } else if (!strcmp(cmd, "home")) {
        rc = check(dse5400_home(s), s, "home");
    } else if (!strcmp(cmd, "focus") && cargc > 1) {
        rc = check(dse5400_set_focus(s, atoi(cargv[1])), s, "focus");
    } else if (!strcmp(cmd, "autofocus")) {
        scan_opts o;
        memset(&o, 0, sizeof o);
        dse5400_default_params(&o.p);
        if (parse_scan_opts(cargc, cargv, &o)) rc = 2;
        else if (!(rc = check(dse5400_initialize(s, fw_check, on_progress, NULL), s, "initialize"))) {
            if (o.p.frame && (rc = check(dse5400_select_frame(s, o.p.frame), s, "frame"))) goto out;
            int best = 0;
            rc = check(dse5400_autofocus(s, &o.p, &best, on_progress, NULL), s, "autofocus");
            done_progress();
            if (!rc) printf("best focus position: %d\n", best);
        }
    } else if (!strcmp(cmd, "preview") || !strcmp(cmd, "scan")) {
        scan_opts o;
        memset(&o, 0, sizeof o);
        dse5400_default_params(&o.p);
        o.p.preview = !strcmp(cmd, "preview");
        if (o.p.preview) o.p.dpi = DSE5400_PREVIEW_DPI;
        if (parse_scan_opts(cargc, cargv, &o) || !o.out) { usage(); rc = 2; }
        else if (!(rc = check(dse5400_initialize(s, fw_check, on_progress, NULL), s, "initialize")))
            rc = do_scan(s, &o, o.out);
    } else if (!strcmp(cmd, "scan-all")) {
        scan_opts o;
        memset(&o, 0, sizeof o);
        dse5400_default_params(&o.p);
        if (parse_scan_opts(cargc, cargv, &o) || !o.out) { usage(); rc = 2; }
        else if (!(rc = check(dse5400_initialize(s, fw_check, on_progress, NULL), s, "initialize"))) {
            dse5400_holder_info h;
            if (!(rc = check(dse5400_get_holder(s, &h), s, "holder"))) {
                const int nf = frames_to_scan(&o, &h);
                for (int f = 1; f <= nf && !rc; f++) {
                    char path[PATH_MAX];
                    snprintf(path, sizeof path, "%s-%d.%s", o.out, f, o.dng ? "dng" : "tiff");
                    o.p.frame = f;
                    if (g_verbose >= 1) fprintf(stderr, "frame %d/%d\n", f, nf);
                    rc = do_scan(s, &o, path);
                }
            }
        }
    } else if (!strcmp(cmd, "probe")) {
        rc = cmd_probe(s, fw_check, cargc, cargv);
    } else if (!strcmp(cmd, "research")) {
        scan_opts o;
        memset(&o, 0, sizeof o);
        dse5400_default_params(&o.p);
        const char *which = "all";
        int k = 1;
        if (cargc > 1 && cargv[1][0] != '-') { which = cargv[1]; k = 2; }
        static const char *tests[] = { "nyquist", "focus", "jitter", "yres", "all", "mtf", "noise", "grain" };
        int known = 0;
        for (int j = 0; j < 8; j++) known |= !strcmp(which, tests[j]);
        if (!known || parse_scan_opts(cargc - k + 1, cargv + k - 1, &o)) { usage(); rc = 2; }
        else if (o.out && mkdir(o.out, 0755) && errno != EEXIST) { perror(o.out); rc = 1; }
        else if (!(rc = check(dse5400_initialize(s, fw_check, on_progress, NULL), s, "initialize"))) {
            char path[PATH_MAX];
            if (!strcmp(which, "mtf")) {
                dse5400_mtf_profile pr[2];
                o.p.film = DSE5400_FILM_POSITIVE_COLOR;
                rc = check(dse5400_research_mtf(s, &o.p, o.out, pr, stdout, on_progress, NULL), s, "research mtf");
                done_progress();
                for (int j = 0; j < 2 && !rc; j++) {
                    dse5400_mtf_profile old;
                    support_path(j ? "scanner-mtf-multi.conf" : "scanner-mtf-1x.conf", path, sizeof path);
                    if (!dse5400_mtf_read(path, &old)) dse5400_mtf_merge(&pr[j], &old);
                    if (dse5400_mtf_write(&pr[j], path) == DSE5400_OK) printf("saved %s\n", path);
                }
            } else if (!strcmp(which, "grain")) {
                dse5400_mtf_profile pr[2];
                dse5400_noise_profile np;
                char p1[PATH_MAX], p2[PATH_MAX];
                support_path("scanner-mtf-1x.conf", p1, sizeof p1);
                support_path("scanner-mtf-multi.conf", p2, sizeof p2);
                if (dse5400_mtf_read(p1, &pr[0]) || dse5400_mtf_read(p2, &pr[1]) || !pr[0].measured[1] || !pr[1].measured[1]) {
                    fprintf(stderr, "dse5400: research grain needs the MTF along the carriage first: research mtf\n");
                    rc = 1;
                } else {
                    const int hn = !dse5400_noise_read(support_path("scanner-noise.conf", path, sizeof path), &np);
                    rc = check(dse5400_research_grain(s, &o.p, o.out, hn ? &np : NULL, pr, stdout, on_progress, NULL), s,
                               "research grain");
                    done_progress();
                    if (!rc && !dse5400_mtf_write(&pr[0], p1) && !dse5400_mtf_write(&pr[1], p2))
                        printf("saved %s\nsaved %s\n", p1, p2);
                }
            } else if (!strcmp(which, "noise")) {
                dse5400_noise_profile np;
                o.p.film = DSE5400_FILM_POSITIVE_COLOR;
                rc = check(dse5400_research_noise(s, &o.p, o.out, &np, stdout, on_progress, NULL), s, "research noise");
                done_progress();
                if (!rc && dse5400_noise_write(&np, support_path("scanner-noise.conf", path, sizeof path)) == DSE5400_OK)
                    printf("saved %s\n", path);
            } else {
                rc = check(dse5400_research(s, &o.p, which, o.out, stdout, on_progress, NULL), s, "research");
                done_progress();
            }
        }
    } else if (!strcmp(cmd, "serve")) {
        rc = cmd_serve(s, fw_check, cargc, cargv);
    } else {
        usage();
        rc = 2;
    }

out:
    if (g_cancel_sig) {
        /* Audit Fix #11: park carriage home and release usb.lock on abort */
        (void)dse5400_home(s);
        rc = 128 + g_cancel_sig;
    }
    dse5400_close(s);
    if (g_trace_log) { fclose(g_trace_log); g_trace_log = NULL; }
    free(g_icc);
    free(g_icc_n);
    return rc;
}
