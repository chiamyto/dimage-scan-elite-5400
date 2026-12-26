/*
 * Protocol-level simulator of a Minolta DiMAGE Scan Elite 5400 (FS-V4,
 * Model 2890, USB 0686:400e, INQUIRY "MINOLTA FS-V4           1.10").
 *
 * Self-contained (depends only on transport.h) so libsimx.so builds cleanly
 * for Unicorn differential testing alongside MFSBaseLib.
 */
#include "transport.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#ifndef M_SQRT2
#define M_SQRT2 1.41421356237309504880
#endif

#define SIM_FOCUS_BEST    37
#define SIM_MAX_PX        5232
#define SIM_MAX_LINES     7800
#define SIM_OPTICAL_DPI   5400
#define SIM_CAL_FMT_LEN   42
#define SIM_CAL_LINES     12   /* 4 per colour */
#define SIM_HW_FOCUS_LIM  190

/* FS-V4 96-byte INQUIRY matching verified DS116E constants:
 * bytes 8..15 "MINOLTA ", 16..31 "FS-V4           ", 32..35 "1.10",
 * bytes 81..84 14 70 1e 78 (5232x7800), bytes 89..90 15 18 (5400 dpi),
 * byte 91 = 0x06, byte 93 = 0x20. */
static const uint8_t k_inquiry[96] = {
    0x06, 0x80, 0x02, 0x42, 0x5b, 0x00, 0x00, 0x00, 'M', 'I', 'N', 'O', 'L', 'T', 'A', ' ',
    'F',  'S',  '-',  'V',  '4',  ' ',  ' ',  ' ',  ' ', ' ', ' ', ' ', ' ', ' ', ' ', ' ',
    '1',  '.',  '1',  '0',  0x20, 0x03, 0x06, 0x67, 0x01, 0x2c, 0x01, 0x2c, 0x01, 0x2c, 0x01, 0x2c,
    0x00, 0x00, 0xd9, 0x96, 0xfa, 0x08, 0x04, 0x04, 0x02, 0x08, 0x08, 0x08, 0xc0, 0xd2, 0xa8, 0x05,
    0x01, 0x01, 0x02, 0x03, 0x04, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0f, 0xff, 0x00, 0x00, 0x00,
    0x00, 0x14, 0x70, 0x1e, 0x78, 0x14, 0x70, 0x1e, 0x78, 0x15, 0x18, 0x06, 0x00, 0x20, 0x00, 0x00,
};

typedef struct {
    uint8_t inquiry[96];
    uint8_t sense_key, asc, ascq;
    int calibrated, initialized;
    int light_reads;
    int reserved, scanning;
    int focus;
    int holder, frame, frames;
    int button_pending;
    /* window */
    int have_window;
    uint16_t xres, yres;
    uint32_t ulx, uly, width, length;
    uint8_t comp, bpc;
    uint16_t line_width, line_count;
    uint8_t bs1, bs2, bs3, bs4, multi_scan, multi_sample;
    uint8_t exp_ir;
    uint16_t exp[3];
    int ir_mode, gd_on, focus_keep;
    uint32_t cal_ppl;
    /* streaming */
    uint64_t sent, total;
    uint32_t line_no;
    int acc_reads;
    int shading_sends;
    int dark_cfg_sends;
    int errors;
    FILE *trace;
    /* test conditions */
    double noise;
    int nega;
    int silver;
    int dust;
    double ir_dx, ir_dy;
    double border;
    double shift;
    int outlier;
    int star, edge;
    double psf, psf_y;
    double breathing;
    double jitter;
    int yres_ok;
    double scan_off;
    int image_scans, reads;
    uint64_t rng;
} sim_t;

static void sense(sim_t *m, uint8_t key, uint8_t asc, uint8_t ascq)
{
    m->sense_key = key; m->asc = asc; m->ascq = ascq;
}

static uint32_t rd24(const uint8_t *p) { return (uint32_t)p[0] << 16 | (uint32_t)p[1] << 8 | p[2]; }
static uint16_t rbe16(const uint8_t *p) { return (uint16_t)((uint16_t)p[0] << 8 | p[1]); }
static uint32_t rbe32(const uint8_t *p) { return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]; }
static void wle16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void wbe16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }

static void bug(sim_t *m, const char *what)
{
    m->errors++;
    fprintf(stderr, "sim: protocol violation: %s\n", what);
    if (m->trace) fprintf(m->trace, "VIOLATION %s\n", what);
}

/* Synthetic slide chart (5232 x 7800 at 5400 dpi) */
static double chart(double x, double y, int c, double blur)
{
    double cx = x - 2616.0, cy = y - 3900.0;
    double r = sqrt(cx * cx + cy * cy);
    double ring = 0.5 + 0.5 * cos(r / 10.0) * exp(-blur * blur * 0.02);
    double grad = (c == 0 ? x / 5232.0 : c == 1 ? y / 7800.0 : 1.0 - x / 5232.0);
    return 0.15 + 0.6 * (0.6 * ring + 0.4 * grad);
}

static double nega_chart(double x, double y, int c, double blur)
{
    static const double base[3] = { 0.60, 0.25, 0.15 }, gam[3] = { 0.55, 0.62, 0.70 };
    double s = chart(x, y, 1, blur);
    return base[c] * pow(10.0, -gam[c] * log10(s / 0.15));
}

/* Synthetic dust specks and scratch transmittance factor (1.0 = clean, <1 = opaque defect) */
static double dust_factor(double x, double y, double scale)
{
    double f = 1.0;
    /* Normalized coords 0..1 across frame so dust appears in crops too */
    double u = x / SIM_MAX_PX, v = y / SIM_MAX_LINES;
    /* Diagonal scratch near centre */
    double sd = fabs((u - 0.5) * 0.7 - (v - 0.5) * 0.7);
    double sl = fabs((u - 0.5) * 0.7 + (v - 0.5) * 0.7);
    if (sl < 0.18 && sd < 0.0008 * (scale > 1 ? scale : 1.0)) f = 0.18;
    /* Repeating grid of small specks so even small cropped frames contain dust */
    double gx = fmod(x, 256.0) - 128.0;
    double gy = fmod(y, 256.0) - 128.0;
    double r1 = sqrt(gx * gx + gy * gy);
    if (r1 < 3.5 * (scale > 1 ? sqrt(scale) : 1.0)) f = f < 0.12 ? f : 0.12;
    double gx2 = fmod(x + 90.0, 192.0) - 96.0;
    double gy2 = fmod(y + 45.0, 192.0) - 96.0;
    double r2 = sqrt(gx2 * gx2 + gy2 * gy2);
    if (r2 < 2.5 * (scale > 1 ? sqrt(scale) : 1.0)) f = f < 0.22 ? f : 0.22;
    return f;
}

#define NGRAT 48
static struct { double fx, fy, ph, amp; } g_grat[NGRAT];

static void init_gratings(void)
{
    uint64_t r = 0x2545f4914f6cdd1dull;
    for (int i = 0; i < NGRAT; i++) {
        double u[3];
        for (int k = 0; k < 3; k++) {
            r ^= r << 13; r ^= r >> 7; r ^= r << 17;
            u[k] = (r >> 11) / 9007199254740992.0;
        }
        double f = 0.05 * pow(24.0, (i + u[0]) / NGRAT);
        double th = M_PI * u[1];
        g_grat[i].fx = f * cos(th);
        g_grat[i].fy = f * sin(th);
        g_grat[i].ph = 2 * M_PI * u[2];
        g_grat[i].amp = 0.25 / sqrt(NGRAT);
    }
}

static double sinc(double x) { return fabs(x) < 1e-9 ? 1 : sin(M_PI * x) / (M_PI * x); }

static double star_pixel(sim_t *m, double x, double y, int c, double blur_steps)
{
    const double sig = m->psf + 0.04 * blur_steps;
    double v = 0.4;
    for (int i = 0; i < NGRAT; i++) {
        const double fx = g_grat[i].fx, fy = g_grat[i].fy, f2 = fx * fx + fy * fy;
        const double h = exp(-2 * M_PI * M_PI * sig * sig * f2) * sinc(fx) * sinc(fy);
        v += g_grat[i].amp * h * cos(2 * M_PI * (fx * x + fy * y) + g_grat[i].ph);
    }
    return v * (c == 0 ? 1.0 : c == 1 ? 0.95 : 0.9);
}

#define EDGE_DEG 5.0
static double edge_pixel(const sim_t *m, double x, double y, double scale, double blur_steps)
{
    const double th = EDGE_DEG * M_PI / 180.0, c = cos(th), s = sin(th);
    const double sx = m->psf + 0.04 * blur_steps, sy = m->psf_y + 0.04 * blur_steps;
    {
        const double px = x - 2616.0, py = y - 3900.0;
        const double d1 = c * px + s * py, d2 = -s * px + c * py;
        const double far = 6 * (sx > sy ? sx : sy) + scale + 1;
        if (d1 < -far || d2 < -far) return 0.85;
        if (d1 > far && d2 > far) return 0.85 * 0.02;
    }
    double v = 0;
    for (int j = 0; j < 4; j++)
        for (int i = 0; i < 4; i++) {
            const double px = x + (i - 1.5) / 4.0 * scale - 2616.0;
            const double py = y + (j - 1.5) / 4.0 * scale - 3900.0;
            const double d1 = c * px + s * py, d2 = -s * px + c * py;
            const double s1 = hypot(sx * c, sy * s), s2 = hypot(sx * s, sy * c);
            const double p1 = s1 > 0 ? 0.5 * erfc(-d1 / (s1 * M_SQRT2)) : d1 > 0;
            const double p2 = s2 > 0 ? 0.5 * erfc(-d2 / (s2 * M_SQRT2)) : d2 > 0;
            v += 0.85 * (1.0 - 0.98 * p1 * p2);
        }
    return v / 16.0;
}

static double gauss(sim_t *m)
{
    double u[2];
    for (int k = 0; k < 2; k++) {
        m->rng ^= m->rng << 13; m->rng ^= m->rng >> 7; m->rng ^= m->rng << 17;
        u[k] = ((m->rng >> 11) + 0.5) / 9007199254740992.0;
    }
    return sqrt(-2.0 * log(u[0])) * cos(6.283185307179586 * u[1]);
}

static void make_rgb_line(sim_t *m, uint8_t *out, double line_d, int apply_dust)
{
    const int deep = m->bpc > 8;
    const uint32_t px = m->line_width / (deep ? 6u : 3u);
    const double scale = (double)SIM_OPTICAL_DPI / m->xres;
    const double off = ((m->image_scans % 2 == 0) ? m->shift : 0) + m->scan_off;
    const double gd_blur = m->gd_on ? 0.35 : 0.0;
    const double blur = fabs((double)(m->focus - SIM_FOCUS_BEST)) + gd_blur;
    const double mag = 1.0 + m->breathing * 1e-6 * (m->focus - SIM_FOCUS_BEST);
    const double pitch = m->yres > SIM_OPTICAL_DPI && m->yres_ok == 2 ? 1.0 : (double)SIM_OPTICAL_DPI / m->yres;
    const double yy = m->uly + (line_d + off) * pitch + 40.0 * (1.0 - 1.0 / mag);
    const int disturbed = m->outlier > 0 && ++m->reads % m->outlier == 0;
    for (uint32_t i = 0; i < px; i++) {
        double xx = 2616.0 + (m->ulx + i * scale - 2616.0) / mag;
        double df = apply_dust ? dust_factor(xx, yy, scale) : 1.0;
        for (int c = 0; c < 3; c++) {
            double v = (m->edge ? edge_pixel(m, xx, yy, scale, blur)
                        : m->star ? star_pixel(m, xx, yy, c, blur)
                        : m->nega ? nega_chart(xx, yy, c, blur)
                        : chart(xx, yy, m->silver ? 1 : c, blur)) *
                       (m->exp[c] ? m->exp[c] / 142.857 : 1.0) * df;
            if (xx < m->border || xx > SIM_MAX_PX - m->border || yy < m->border || yy > SIM_MAX_LINES - m->border)
                v = 0;
            if (m->noise > 0) v += m->noise * (m->gd_on ? 0.85 : 1.0) * gauss(m);
            if (disturbed) v += 0.25;
            if (v < 0) v = 0;
            if (v > 1.0) v = 1.0;
            if (deep) wle16(out + (i * 3u + (uint32_t)c) * 2u, (uint16_t)(v * 65535.0));
            else out[i * 3u + (uint32_t)c] = (uint8_t)(v * 255.0);
        }
    }
}

/* Fill IR half-line (samples placed at indices 0, 3, 6, ... matching MFSBaseLib) */
static void make_ir_line(sim_t *m, uint8_t *out, double line_d)
{
    const int deep = m->bpc > 8;
    const uint32_t px = m->line_width / (deep ? 6u : 3u);
    const double scale = (double)SIM_OPTICAL_DPI / m->xres;
    const double pitch = (double)SIM_OPTICAL_DPI / m->yres;
    const double yy = m->uly + (line_d + m->ir_dy) * pitch;
    const double eir = m->exp_ir ? m->exp_ir / 100.0 : 1.0;
    memset(out, 0, m->line_width);
    for (uint32_t i = 0; i < px; i++) {
        double xx = m->ulx + (i + m->ir_dx) * scale;
        double v;
        if (m->silver) {
            /* Silver-halide B&W: IR strongly tracks visible silver density */
            v = chart(xx, yy, 1, 0.0) * 0.90;
        } else {
            v = 0.88 * eir * (m->dust ? dust_factor(xx, yy, scale) : 1.0);
        }
        if (m->noise > 0) v += m->noise * 0.5 * gauss(m);
        if (v < 0) v = 0;
        if (v > 1.0) v = 1.0;
        if (deep) wle16(out + i * 6u, (uint16_t)(v * 65535.0));
        else out[i * 3u] = (uint8_t)(v * 255.0);
    }
}

static int do_read(sim_t *m, const uint8_t *c, uint8_t *data, size_t len)
{
    uint8_t dtc = c[2];
    uint32_t n = rd24(c + 6);
    if (n != len) { bug(m, "READ length mismatch"); return 2; }
    if (c[4] != 0x0a || c[5] != 0x0d) bug(m, "READ qualifier is not 0x0a0d");
    memset(data, 0, len);
    switch (dtc) {
    case 0x00: { /* image */
        if (!m->scanning) { sense(m, 5, 0x2c, 0); return 2; }
        if (!m->line_width) { bug(m, "image READ zero line width"); return 2; }
        int endless = (m->bs3 & 4) != 0;
        int wire_mult = m->ir_mode ? (m->multi_sample ? 3 : 2) : 1;
        size_t wire_line = (size_t)m->line_width * (size_t)wire_mult;
        if (len % wire_line) { bug(m, "image READ not a whole number of wire lines"); return 2; }
        for (size_t o = 0; o < len; o += wire_line) {
            if (!endless && m->sent >= m->total) { bug(m, "image READ past end of window"); return 2; }
            double y_ir = endless ? 0.0 : (double)m->line_no;
            /* At >1350 dpi with IR, real FS-V4 RGB leads IR by 1 line so
             * DoExtractRGBData's RGB[y-1] pairing cancels cleanly. */
            double y_rgb = (m->ir_mode && m->xres > 1350) ? (y_ir + 1.0) : y_ir;
            if (m->ir_mode) {
                make_ir_line(m, data + o, y_ir);
                make_rgb_line(m, data + o + m->line_width, y_rgb, m->dust);
                if (m->multi_sample) {
                    make_rgb_line(m, data + o + 2u * m->line_width, y_rgb, m->dust);
                }
                m->sent += m->line_width;
                if (!endless) {
                    unsigned pairs = m->multi_sample ? (m->multi_sample >> 1) : 1u;
                    if (!pairs) pairs = 1u;
                    if ((m->sent / m->line_width) % pairs == 0) m->line_no++;
                }
            } else {
                make_rgb_line(m, data + o, y_rgb, m->dust);
                m->sent += m->line_width;
                if (!endless) {
                    unsigned per = m->multi_sample ? m->multi_sample : 1u;
                    if ((m->sent / m->line_width) % per == 0) m->line_no++;
                }
            }
        }
        return 0;
    }
    case 0x60: /* FS-V4 calibration format: 42 bytes (0x2a) */
        if (len != SIM_CAL_FMT_LEN) bug(m, "READ 0x60 length != 42 (0x2a)");
        m->cal_ppl = (m->xres == 2700 || m->xres == 2616) ? 2700u : 5400u;
        wbe16(data, (uint16_t)m->cal_ppl);
        data[2] = 2;
        data[3] = SIM_CAL_LINES;
        data[4] = m->initialized ? (m->calibrated ? 0 : 2) : 1;
        data[5] = 0x0c; /* dark data available, colour */
        wbe16(data + 9, 0x00f0);  wbe16(data + 11, 0x00f0); wbe16(data + 13, 0x00f0);
        wbe16(data + 15, 0x0002); wbe16(data + 17, 0x0002); wbe16(data + 19, 0x0002);
        wle16(data + 21, 1000);   wle16(data + 23, 1100);   wle16(data + 25, 1200);
        wle16(data + 27, 20000);  wle16(data + 29, 200);
        wle16(data + 0x21, 0);    wle16(data + 0x23, 0);    wle16(data + 0x25, 0);
        data[0x27] = 0;
        return 0;
    case 0x62: case 0x61: case 0x66: { /* cal_mode == 3: 2x wire size (IR half + RGB half) */
        uint32_t ppl = m->cal_ppl ? m->cal_ppl : 5400u;
        size_t half = (size_t)SIM_CAL_LINES * ppl * 2u;
        size_t want = half * 2u;
        if (len != want) { bug(m, "calibration data length (expected 2x for FS-V4)"); return 2; }
        size_t slb = (size_t)ppl * 3u * 2u;
        uint32_t nl = (uint32_t)(half / slb);
        for (uint32_t y = 0; y < nl; y++) {
            uint8_t *ir_row  = data + (size_t)y * 2u * slb;
            uint8_t *rgb_row = ir_row + slb;
            for (uint32_t x = 0; x < ppl; x++) {
                double vir = (dtc == 0x66) ? 450.0 + (x % 5) * 2.0 : 42000.0 + 4000.0 * sin(x / 600.0);
                wle16(ir_row + x * 6u, (uint16_t)vir);
                for (uint32_t ch = 0; ch < 3u; ch++) {
                    double v = (dtc == 0x66) ? 600.0 + (x % 7) * 3.0 : 40000.0 + 8000.0 * sin(x / 500.0);
                    wle16(rgb_row + (x * 3u + ch) * 2u, (uint16_t)v);
                }
            }
        }
        if (dtc != 0x66) m->calibrated = 1;
        return 0;
    }
    case 0x6c:
        if (len != 0x18) bug(m, "accel request length");
        m->acc_reads++;
        wbe16(data, 64);
        wbe16(data + 2, 16);
        data[4] = 0; data[5] = 0; data[6] = 0; data[7] = 3;
        data[8] = 0; data[9] = 0; data[10] = 0x10; data[11] = 0;
        wbe16(data + 12, 200);
        wbe16(data + 14, 50);
        data[16] = 0;
        data[17] = m->acc_reads <= 1 ? 1 : 0;
        return 0;
    case 0x70: /* FS-V4 raw info: 42 bytes (0x2a) */
        if (len != SIM_CAL_FMT_LEN) bug(m, "READ 0x70 length != 42 (0x2a)");
        wbe16(data, 512); data[2] = 3; data[3] = 1; data[5] = 0;
        return 0;
    case 0x71:
        memset(data, 0xa0, len);
        return 0;
    case 0x87:
        data[0] = (uint8_t)m->holder;
        data[1] = (uint8_t)m->frame;
        data[2] = (uint8_t)m->frames;
        return 0;
    case 0x90:
        if (getenv("DSE5400_SIM_FW_PENDING")) data[0] = 1;
        return 0;
    case 0xa0:
        data[0] = m->light_reads++ < 2 ? 3 : 0;
        return 0;
    case 0xa1: /* Quick Scan button latch (8 bytes) */
        if (len != 8) bug(m, "READ 0xA1 length != 8");
        data[0] = m->button_pending ? 1 : 0;
        return 0;
    case 0x69:
        if (len >= 0x16) { data[0x14] = 0; data[0x15] = 2; }
        return 0;
    }
    sense(m, 5, 0x24, 0);
    return 2;
}

static int do_send(sim_t *m, const uint8_t *c, const uint8_t *data, size_t len)
{
    uint8_t dtc = c[2];
    uint16_t q = rbe16(c + 4);
    if (rd24(c + 6) != len) { bug(m, "SEND length mismatch"); return 2; }
    switch (dtc) {
    case 0x92: m->initialized = 1; return 0;
    case 0x91: /* DarkCalibrationV4 gain cfg (8 bytes) */
        if (len != 8) bug(m, "SEND 0x91 length != 8");
        m->dark_cfg_sends++;
        if (m->trace)
            fprintf(m->trace, "DARK_CFG %02x %02x %02x\n",
                    len > 0 ? data[0] : 0, len > 1 ? data[1] : 0, len > 2 ? data[2] : 0);
        return 0;
    case 0xa1: /* Quick Scan button latch clear (8 bytes) */
        if (len != 8) bug(m, "SEND 0xA1 length != 8");
        if (len > 0 && (data[0] & 0x01)) m->button_pending = 0;
        return 0;
    case 0x88: {
        uint16_t w = rbe16(data);
        int pos = (w & 0x8000) ? (int)(w & 0x7fff) : -(int)w;
        if (pos < -SIM_HW_FOCUS_LIM || pos > SIM_HW_FOCUS_LIM)
            bug(m, "SEND 0x88 focus exceeds [-190, +190]");
        m->focus = pos;
        return 0;
    }
    case 0x87:
        if (data[1] == 0xff) { m->holder = 0xff; m->frames = 0; m->frame = 0; return 0; }
        if (data[1] > m->frames) { sense(m, 3, 0x81, 4); return 2; }
        m->frame = data[1];
        return 0;
    case 0x82:
        if (!m->have_window) bug(m, "shading sent before SET WINDOW");
        if (q > 5) bug(m, "bad shading qualifier");
        if (len % 2) bug(m, "odd shading length");
        m->shading_sends++;
        return 0;
    case 0x6c:
        if (len != 64) bug(m, "accel table length");
        return 0;
    case 0x81:
        if (len != 512) bug(m, "gamma length");
        return 0;
    case 0x90: {
        uint32_t sum = 0;
        if (len < 5) { bug(m, "firmware image too short"); return 2; }
        for (size_t i = 0; i < len - 4; i++) sum += data[i];
        uint32_t got = (uint32_t)data[len - 4] | (uint32_t)data[len - 3] << 8 |
                       (uint32_t)data[len - 2] << 16 | (uint32_t)data[len - 1] << 24;
        if (got != sum) bug(m, "firmware checksum mismatch");
        if (m->trace) fprintf(m->trace, "FIRMWARE %zu bytes, checksum %08x ok\n", len - 4, sum);
        return 0;
    }
    }
    sense(m, 5, 0x24, 0);
    return 2;
}

static int do_set_window(sim_t *m, const uint8_t *w, size_t len)
{
    if (len < 0x3d) { bug(m, "window too short"); return 2; }
    uint16_t dl = rbe16(w + 6);
    if (dl != 0x33 && dl != 0x3e) bug(m, "window descriptor length");
    const uint8_t *d = w + 8;
    m->xres = rbe16(d + 2);
    m->yres = rbe16(d + 4);
    m->ulx = rbe32(d + 6);
    m->uly = rbe32(d + 10);
    m->width = rbe32(d + 14);
    m->length = rbe32(d + 18);
    m->comp = d[25];
    m->bpc = d[26];
    m->bs1 = d[42];
    m->line_width = rbe16(d + 45);
    m->line_count = rbe16(d + 47);
    m->bs2 = d[49];
    m->bs3 = 0;
    m->bs4 = 0;
    m->ir_mode = 0;
    m->gd_on = 0;
    m->focus_keep = 0;
    m->multi_scan = 0;
    m->multi_sample = 0;
    if (dl == 0x3e) {
        m->exp_ir = d[50];
        m->exp[0] = rbe16(d + 51);
        m->exp[1] = rbe16(d + 53);
        m->exp[2] = rbe16(d + 55);
        m->bs3 = d[57];
        m->multi_scan = d[58];
        m->multi_sample = (m->bs3 & 0x02) ? d[61] : 0;
        m->bs4 = (len > 70) ? d[62] : 0;
        m->ir_mode = (m->bs3 & 0x01) != 0;
        m->gd_on = (m->bs4 & 0x01) != 0;
        m->focus_keep = (m->bs4 & 0x02) != 0;
    }
    if (!m->xres || !m->yres) bug(m, "zero resolution");
    if ((m->yres > SIM_OPTICAL_DPI || m->xres > SIM_OPTICAL_DPI) &&
        !(m->yres_ok && m->xres <= SIM_OPTICAL_DPI)) {
        sense(m, 5, 0x26, 0);
        return 2;
    }
    if (m->bpc != 0x0c && m->bpc != 0x08) bug(m, "unexpected bpc (expected 12 or 8 on FS-V4)");
    if (m->comp != 5 && m->comp != 2) bug(m, "unexpected image composition");
    if (m->line_width == 0 || m->line_count == 0) bug(m, "empty window");
    m->have_window = 1;
    if (m->trace)
        fprintf(m->trace, "WINDOW %ux%u dpi ul %u,%u ext %ux%u line %u B x %u bpc %u bs1 %02x bs2 %02x bs3 %02x bs4 %02x exp %u/%u/%u ir %u ms %u gd %d\n",
                m->xres, m->yres, m->ulx, m->uly, m->width, m->length, m->line_width, m->line_count,
                m->bpc, m->bs1, m->bs2, m->bs3, m->bs4, m->exp[0], m->exp[1], m->exp[2],
                m->exp_ir, m->multi_sample, m->gd_on);
    return 0;
}

static int sim_exec(dse5400_transport *t, const uint8_t c[10], enum dse5400_dir dir,
                    void *data, size_t len, uint8_t *status)
{
    sim_t *m = t->priv;
    int st = 0;
    if (m->trace) {
        fprintf(m->trace, "CDB");
        for (int i = 0; i < 10; i++) fprintf(m->trace, " %02x", c[i]);
        fprintf(m->trace, " %s %zu\n", dir == DSE5400_DIR_IN ? "in" : dir == DSE5400_DIR_OUT ? "out" : "-", len);
    }
    switch (c[0]) {
    case 0x00: st = 0; break;
    case 0x03:
        memset(data, 0, len);
        if (len >= 14) {
            ((uint8_t *)data)[0] = 0x70;
            ((uint8_t *)data)[2] = m->sense_key;
            ((uint8_t *)data)[12] = m->asc;
            ((uint8_t *)data)[13] = m->ascq;
        }
        break;
    case 0x12:
        if (dir != DSE5400_DIR_IN || len != 0x60 || c[4] != 0x60) bug(m, "INQUIRY layout");
        memcpy(data, m->inquiry, len < 96 ? len : 96);
        break;
    case 0x16: m->reserved = 1; break;
    case 0x17: m->reserved = 0; m->scanning = 0; break;
    case 0x1b:
        if (!m->have_window) { bug(m, "SCAN without window"); st = 2; break; }
        if (!m->reserved) bug(m, "SCAN without RESERVE UNIT");
        m->scanning = 1;
        m->sent = 0;
        m->line_no = 0;
        if (m->line_count >= 64) {
            m->image_scans++;
            m->scan_off = m->jitter > 0 ? m->jitter * gauss(m) : 0;
            if (m->trace && m->jitter > 0) fprintf(m->trace, "SCANOFF %.5f\n", m->scan_off);
        }
        m->acc_reads = 0;
        {
            uint64_t mult = m->multi_sample ? m->multi_sample : 1u;
            if (m->ir_mode && m->multi_sample) mult = (m->multi_sample >> 1) ? (m->multi_sample >> 1) : 1u;
            m->total = (uint64_t)m->line_width * (uint64_t)m->line_count * mult;
        }
        break;
    case 0x24:
        if (dir != DSE5400_DIR_OUT || rd24(c + 6) != len) bug(m, "SET WINDOW layout");
        st = do_set_window(m, data, len);
        break;
    case 0x28:
        if (dir != DSE5400_DIR_IN) bug(m, "READ direction");
        st = do_read(m, c, data, len);
        break;
    case 0x2a:
        if (dir != DSE5400_DIR_OUT) bug(m, "SEND direction");
        st = do_send(m, c, data, len);
        break;
    case 0x31:
        break;
    default:
        sense(m, 5, 0x20, 0);
        st = 2;
    }
    if (st == 0) sense(m, 0, 0, 0);
    if (m->trace) fprintf(m->trace, "  -> status %d\n", st);
    *status = (uint8_t)st;
    return 0;
}

static void sim_close(dse5400_transport *t)
{
    sim_t *m = t->priv;
    if (m) {
        if (m->trace) fclose(m->trace);
        if (m->errors) fprintf(stderr, "sim: %d protocol violation(s)\n", m->errors);
        free(m);
    }
    free(t);
}

dse5400_transport *dse5400_sim_open(const char *firmware_path, char *err, size_t errlen)
{
    sim_t *m = calloc(1, sizeof *m);
    dse5400_transport *t = calloc(1, sizeof *t);
    if (!m || !t) {
        free(m); free(t);
        if (err) snprintf(err, errlen, "out of memory");
        return NULL;
    }
    memcpy(m->inquiry, k_inquiry, 96);
    const char *src = "built-in";
    if (firmware_path) {
        FILE *f = fopen(firmware_path, "rb");
        if (f) {
            static uint8_t buf[0x80000];
            size_t n = fread(buf, 1, sizeof buf, f);
            fclose(f);
            for (size_t i = 16; i + 5 <= n; i++) {
                if (memcmp(buf + i, DSE5400_FW_PRODUCT_ID, 5) == 0 && i + 0x14 <= n) {
                    memcpy(m->inquiry + 32, buf + i + 0x10, 4);
                    src = firmware_path;
                    break;
                }
            }
        }
    }
    m->holder = 2; /* FH-M10 35 mm strip holder (6 frames) */
    m->frames = 6;
    m->frame = 1;
    const char *ev;
    if ((ev = getenv("DSE5400_SIM_SLIDE")) && atoi(ev)) { m->holder = 3; m->frames = 4; }
    if ((ev = getenv("DSE5400_SIM_BUTTON")) && atoi(ev)) m->button_pending = 1;
    if ((ev = getenv("DSE5400_SIM_NOISE"))) m->noise = atof(ev);
    if ((ev = getenv("DSE5400_SIM_FILM"))) {
        m->nega = !strcmp(ev, "nega");
        m->silver = !strcmp(ev, "bw") || !strcmp(ev, "nega_bw");
    }
    if ((ev = getenv("DSE5400_SIM_SILVER")) && atoi(ev)) m->silver = 1;
    if ((ev = getenv("DSE5400_SIM_DUST"))) m->dust = atoi(ev);
    else m->dust = 1; /* default synthetic dust/scratches for IR pipeline verification */
    if ((ev = getenv("DSE5400_SIM_IR_SHIFT"))) {
        sscanf(ev, "%lf,%lf", &m->ir_dx, &m->ir_dy);
    }
    if ((ev = getenv("DSE5400_SIM_BORDER"))) m->border = atof(ev);
    if ((ev = getenv("DSE5400_SIM_SHIFT"))) m->shift = atof(ev);
    if ((ev = getenv("DSE5400_SIM_OUTLIER"))) m->outlier = atoi(ev);
    if ((ev = getenv("DSE5400_SIM_CHART"))) { m->star = !strcmp(ev, "star"); m->edge = !strcmp(ev, "edge"); }
    if (m->star) init_gratings();
    m->psf = (ev = getenv("DSE5400_SIM_PSF")) ? atof(ev) : 0.35;
    m->psf_y = (ev = getenv("DSE5400_SIM_PSF_Y")) ? atof(ev) : m->psf;
    if ((ev = getenv("DSE5400_SIM_BREATHING"))) m->breathing = atof(ev);
    if ((ev = getenv("DSE5400_SIM_JITTER"))) m->jitter = atof(ev);
    if ((ev = getenv("DSE5400_SIM_YRES"))) m->yres_ok = atoi(ev);
    m->rng = 0x9e3779b97f4a7c15ull;
    const char *tr = getenv("DSE5400_SIM_TRACE");
    if (tr) m->trace = fopen(tr, "w");
    t->priv = m;
    t->exec = sim_exec;
    t->close = sim_close;
    t->lock_fd = -1;
    snprintf(t->description, sizeof t->description, "simulated FS-V4 (Elite 5400, %s)", src);
    return t;
}
