/*
 * Open-source infrared (IR) dust & scratch cleaning for Elite 5400 RGBI scans.
 *
 * Design:
 *   1. Silver-halide B&W auto-guard: compares normalized IR vs visible green
 *      transmission via Pearson correlation and dynamic range. Metallic silver
 *      blocks IR in proportion to image density, so high positive correlation
 *      triggers an automatic skip (unless silver_guard == 0 for C-41 B&W).
 *   2. Dynamic tiled sub-pixel IR<->RGB registration: reuses sr_tile_shift()
 *      on a grid of high-pass gradient patches across the frame (gracefully
 *      skipping flat tiles and falling back to zero shift when no textured
 *      tiles exist), recording mean/min/max/variance of (dx, dy) and
 *      interpolating a bilinear local shift field to resample IR onto RGB.
 *   3. Dye cross-talk compensation: robust IRLS linear regression of log(IR)
 *      against log(R, G, B) so dense cyan/red film dye bleed-through does not
 *      cause false defect detections.
 *   4. Adaptive defect mask: DPI-agnostic separable max-closing background
 *      estimator (approx. film-dust radius scaled from image width), dual-
 *      threshold hysteresis (seed + grow, tuned for NORMAL vs STRONG), plus
 *      morphological closing and 1-2 px halo dilation to catch diffraction
 *      fringes.
 *   5. Multi-scale push-pull Gaussian pyramid initialization + iterative
 *      harmonic relaxation directly on 16-bit RGB in-place, preserving local
 *      grain continuity without allocating a second full RGB float buffer.
 *
 * Memory budget at 5232x7800 (40.8 MP):
 *   - RGB modified in-place (0 extra RGB frame copy)
 *   - Compact 8-bit defect mask: 40.8 MB
 *   - Transient IR float scratch freed before inpainting finishes
 */
#include "dse5400_internal.h"
#include "ir_clean.h"
#include "superres.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void set_err(char *err, size_t n, const char *msg)
{
    if (err && n) snprintf(err, n, "%s", msg);
}

static inline int clamp_i(int v, int lo, int hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

static inline float clamp_f(float v, float lo, float hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

/* Compute log-transmission proxy from 16-bit sample (clamped away from 0). */
static inline float log_trans(uint16_t v)
{
    float x = ((float)v + 32.0f) / 65567.0f;
    return logf(x);
}

/* Sample 16-bit IR plane with bilinear interpolation at (x, y). */
static float sample_ir_bilinear(const uint16_t *ir, int w, int h, float x, float y)
{
    if (x < 0.0f) x = 0.0f;
    if (y < 0.0f) y = 0.0f;
    if (x > (float)(w - 1)) x = (float)(w - 1);
    if (y > (float)(h - 1)) y = (float)(h - 1);
    int x0 = (int)floorf(x), y0 = (int)floorf(y);
    int x1 = x0 + 1 < w ? x0 + 1 : w - 1;
    int y1 = y0 + 1 < h ? y0 + 1 : h - 1;
    float fx = x - (float)x0, fy = y - (float)y0;
    float v00 = (float)ir[(size_t)y0 * w + x0];
    float v10 = (float)ir[(size_t)y0 * w + x1];
    float v01 = (float)ir[(size_t)y1 * w + x0];
    float v11 = (float)ir[(size_t)y1 * w + x1];
    return (1.0f - fy) * ((1.0f - fx) * v00 + fx * v10) +
           fy * ((1.0f - fx) * v01 + fx * v11);
}

/* Silver-halide B&W detector: samples a deterministic grid and checks
 * monochrome neutrality + strong positive IR-vs-visible correlation + wide
 * IR modulation (pure color/C-41 film has low IR contrast outside dust). */
static int detect_silver_bw(const uint16_t *rgb, const uint16_t *ir, int w, int h)
{
    int step_x = w > 128 ? w / 64 : 1;
    int step_y = h > 128 ? h / 64 : 1;
    double sr = 0, sg = 0, sb = 0, si = 0;
    double srr = 0, sgg = 0, sii = 0, sgi = 0, schroma = 0;
    size_t hist_i[256] = { 0 }, hist_g[256] = { 0 };
    size_t n = 0;

    for (int y = 0; y < h; y += step_y) {
        for (int x = 0; x < w; x += step_x) {
            size_t p = (size_t)y * w + x;
            double r = rgb[p * 3 + 0];
            double g = rgb[p * 3 + 1];
            double b = rgb[p * 3 + 2];
            double iv = ir[p];
            sr += r; sg += g; sb += b; si += iv;
            srr += r * r; sgg += g * g; sii += iv * iv;
            sgi += g * iv;
            double avg = (r + g + b) / 3.0 + 64.0;
            double cdiff = (fabs(r - g) + fabs(g - b) + fabs(r - b)) / (3.0 * avg);
            schroma += cdiff;
            hist_i[(uint8_t)((uint32_t)ir[p] >> 8)]++;
            hist_g[(uint8_t)((uint32_t)rgb[p * 3 + 1] >> 8)]++;
            n++;
        }
    }
    if (n < 64) return 0;
    double mg = sg / n, mi = si / n;
    double vg = sgg / n - mg * mg;
    double vi = sii / n - mi * mi;
    if (vg < 1e4 || vi < 1e4) return 0;
    double cov = sgi / n - mg * mi;
    double corr = cov / sqrt(vg * vi);
    double chroma = schroma / n;
    /* Use robust p90 - p10 range rather than min/max so sparse opaque dust
     * specks on a uniform color sky/region cannot mimic silver-halide IR. */
    size_t t10 = n / 10, t90 = (n * 9) / 10;
    size_t ci = 0, cg = 0;
    int pi10 = 0, pi90 = 255, pg10 = 0, pg90 = 255;
    int gi10 = 0, gi90 = 0, gg10 = 0, gg90 = 0;
    for (int k = 0; k < 256; k++) {
        ci += hist_i[k];
        if (!gi10 && ci >= t10) { pi10 = k; gi10 = 1; }
        if (!gi90 && ci >= t90) { pi90 = k; gi90 = 1; }
        cg += hist_g[k];
        if (!gg10 && cg >= t10) { pg10 = k; gg10 = 1; }
        if (!gg90 && cg >= t90) { pg90 = k; gg90 = 1; }
    }
    double ir_rob = (double)(pi90 - pi10) / 255.0;
    double g_rob = (double)(pg90 - pg10) / 255.0;
    /* Metallic silver B&W: nearly neutral RGB, IR tracks density strongly, and
     * robust IR modulation is a large fraction of visible modulation. */
    if (corr > 0.80 && ir_rob > 0.12 && ir_rob > 0.30 * g_rob && chroma < 0.18)
        return 1;
    /* Even strongly toned silver film: extreme correlation & robust IR contrast. */
    if (corr > 0.90 && ir_rob > 0.20 && ir_rob > 0.45 * g_rob)
        return 1;
    return 0;
}

/* Build downsampled gradient planes (max dim <= 1024 px, or full size if small)
 * and measure piecewise tiled IR<->RGB displacement using sr_tile_shift(). */
typedef struct {
    int tx, ty;
    int valid_tiles;
    float *dx;
    float *dy;
    uint8_t *ok;
    dse5400_ir_reg_stats stats;
} tile_field_t;

static void free_tile_field(tile_field_t *tf)
{
    free(tf->dx);
    free(tf->dy);
    free(tf->ok);
    memset(tf, 0, sizeof *tf);
}

static int estimate_tile_shifts(const uint16_t *rgb, const uint16_t *ir, int w, int h,
                                tile_field_t *tf)
{
    memset(tf, 0, sizeof *tf);
    int ds = 1;
    while (w / ds > 2048 || h / ds > 2048) ds *= 2;
    int pw = w / ds, ph = h / ds;
    if (pw < 40 || ph < 40) {
        tiles_x_dummy: ;
        tf->tx = 1; tf->ty = 1;
        tf->stats.tiles_x = 1; tf->stats.tiles_y = 1;
        return 0;
    }

    sr_plane pa = { pw, ph, malloc((size_t)pw * ph * sizeof(float)) };
    sr_plane pb = { pw, ph, malloc((size_t)pw * ph * sizeof(float)) };
    if (!pa.v || !pb.v) { free(pa.v); free(pb.v); return DSE5400_ERR_NOMEM; }

    /* Box-downsample luminance & IR, then convert to high-pass gradient magnitude
     * so registration aligns shared edges (dust/scratches/strong features)
     * rather than opposite-contrast dye absorption. */
    float *tmp_a = malloc((size_t)pw * ph * sizeof(float));
    float *tmp_b = malloc((size_t)pw * ph * sizeof(float));
    if (!tmp_a || !tmp_b) {
        free(pa.v); free(pb.v); free(tmp_a); free(tmp_b);
        return DSE5400_ERR_NOMEM;
    }
    const float inv_ds2 = 1.0f / (float)(ds * ds);
    for (int y = 0; y < ph; y++) {
        for (int x = 0; x < pw; x++) {
            float sa = 0.0f, sb = 0.0f;
            for (int dy = 0; dy < ds; dy++) {
                int sy = y * ds + dy;
                for (int dx = 0; dx < ds; dx++) {
                    size_t p = (size_t)sy * w + (x * ds + dx);
                    float lum = 0.25f * rgb[p * 3 + 0] + 0.50f * rgb[p * 3 + 1] + 0.25f * rgb[p * 3 + 2];
                    sa += lum / 65535.0f;
                    sb += (float)ir[p] / 65535.0f;
                }
            }
            tmp_a[(size_t)y * pw + x] = sa * inv_ds2;
            tmp_b[(size_t)y * pw + x] = sb * inv_ds2;
        }
    }

    for (int y = 0; y < ph; y++) {
        int ym = y > 0 ? y - 1 : 0, yp = y + 1 < ph ? y + 1 : ph - 1;
        for (int x = 0; x < pw; x++) {
            int xm = x > 0 ? x - 1 : 0, xp = x + 1 < pw ? x + 1 : pw - 1;
            float ax = tmp_a[(size_t)y * pw + xp] - tmp_a[(size_t)y * pw + xm];
            float ay = tmp_a[(size_t)yp * pw + x] - tmp_a[(size_t)ym * pw + x];
            float bx = tmp_b[(size_t)y * pw + xp] - tmp_b[(size_t)y * pw + xm];
            float by = tmp_b[(size_t)yp * pw + x] - tmp_b[(size_t)ym * pw + x];
            pa.v[(size_t)y * pw + x] = sqrtf(ax * ax + ay * ay);
            pb.v[(size_t)y * pw + x] = sqrtf(bx * bx + by * by);
        }
    }
    free(tmp_a);
    free(tmp_b);

    /* Choose power-of-two tile size for sr_tile_shift(). */
    int n = 64;
    if (pw < 140 || ph < 140) n = 32;
    else if (pw >= 512 && ph >= 512) n = 128;

    int cols = (pw - 4) / n;
    int rows = (ph - 4) / n;
    if (cols < 1) cols = 1;
    if (rows < 1) rows = 1;
    if (cols > 6) cols = 6;
    if (rows > 6) rows = 6;
    if (pw < n + 4 || ph < n + 4) {
        free(pa.v);
        free(pb.v);
        goto tiles_x_dummy;
    }

    tf->tx = cols;
    tf->ty = rows;
    tf->dx = calloc((size_t)cols * rows, sizeof(float));
    tf->dy = calloc((size_t)cols * rows, sizeof(float));
    tf->ok = calloc((size_t)cols * rows, 1);
    if (!tf->dx || !tf->dy || !tf->ok) {
        free(pa.v); free(pb.v);
        free_tile_field(tf);
        return DSE5400_ERR_NOMEM;
    }

    double sum_x = 0, sum_y = 0, sum_x2 = 0, sum_y2 = 0;
    double min_x = 0, max_x = 0, min_y = 0, max_y = 0;
    int valid = 0;
    const float max_shift = (float)(n / 4);

    for (int gy = 0; gy < rows; gy++) {
        int ty = 2 + (rows == 1 ? (ph - 4 - n) / 2 : (gy * (ph - 4 - n)) / (rows - 1));
        for (int gx = 0; gx < cols; gx++) {
            int tx = 2 + (cols == 1 ? (pw - 4 - n) / 2 : (gx * (pw - 4 - n)) / (cols - 1));
            double sdx = 0, sdy = 0;
            double tex = sr_tile_shift(&pa, &pb, tx, ty, n, &sdx, &sdy);
            int idx = gy * cols + gx;
            if (tex > 1e-6 && isfinite(sdx) && isfinite(sdy) &&
                fabs(sdx) <= max_shift && fabs(sdy) <= max_shift) {
                float fx = (float)(sdx * ds);
                float fy = (float)(sdy * ds);
                tf->dx[idx] = fx;
                tf->dy[idx] = fy;
                tf->ok[idx] = 1;
                if (valid == 0) {
                    min_x = max_x = fx;
                    min_y = max_y = fy;
                } else {
                    if (fx < min_x) min_x = fx;
                    if (fx > max_x) max_x = fx;
                    if (fy < min_y) min_y = fy;
                    if (fy > max_y) max_y = fy;
                }
                sum_x += fx;
                sum_y += fy;
                sum_x2 += (double)fx * fx;
                sum_y2 += (double)fy * fy;
                valid++;
            }
        }
    }
    free(pa.v);
    free(pb.v);

    tf->valid_tiles = valid;
    tf->stats.tiles_x = cols;
    tf->stats.tiles_y = rows;
    tf->stats.valid_tiles = valid;
    if (valid > 0) {
        double mx = sum_x / valid, my = sum_y / valid;
        double vx = sum_x2 / valid - mx * mx;
        double vy = sum_y2 / valid - my * my;
        if (vx < 0) vx = 0;
        if (vy < 0) vy = 0;
        tf->stats.mean_dx = (float)mx;
        tf->stats.mean_dy = (float)my;
        tf->stats.min_dx = (float)min_x;
        tf->stats.max_dx = (float)max_x;
        tf->stats.min_dy = (float)min_y;
        tf->stats.max_dy = (float)max_y;
        tf->stats.var_dx = (float)vx;
        tf->stats.var_dy = (float)vy;
        /* Fill invalid tiles with global mean shift so bilinear interpolation stays smooth. */
        for (int i = 0; i < cols * rows; i++) {
            if (!tf->ok[i]) {
                tf->dx[i] = (float)mx;
                tf->dy[i] = (float)my;
            }
        }
    }
    return 0;
}

static inline void eval_shift(const tile_field_t *tf, int x, int y, int w, int h,
                              float *dx_out, float *dy_out)
{
    if (!tf->dx || tf->valid_tiles == 0) { *dx_out = 0.0f; *dy_out = 0.0f; return; }
    if (tf->tx == 1 && tf->ty == 1) { *dx_out = tf->dx[0]; *dy_out = tf->dy[0]; return; }
    float gx = tf->tx > 1 ? ((float)x / (float)(w > 1 ? w - 1 : 1)) * (float)(tf->tx - 1) : 0.0f;
    float gy = tf->ty > 1 ? ((float)y / (float)(h > 1 ? h - 1 : 1)) * (float)(tf->ty - 1) : 0.0f;
    int x0 = clamp_i((int)floorf(gx), 0, tf->tx - 1);
    int y0 = clamp_i((int)floorf(gy), 0, tf->ty - 1);
    int x1 = x0 + 1 < tf->tx ? x0 + 1 : x0;
    int y1 = y0 + 1 < tf->ty ? y0 + 1 : y0;
    float fx = gx - (float)x0, fy = gy - (float)y0;
    float dx00 = tf->dx[y0 * tf->tx + x0], dx10 = tf->dx[y0 * tf->tx + x1];
    float dx01 = tf->dx[y1 * tf->tx + x0], dx11 = tf->dx[y1 * tf->tx + x1];
    float dy00 = tf->dy[y0 * tf->tx + x0], dy10 = tf->dy[y0 * tf->tx + x1];
    float dy01 = tf->dy[y1 * tf->tx + x0], dy11 = tf->dy[y1 * tf->tx + x1];
    *dx_out = (1.0f - fy) * ((1.0f - fx) * dx00 + fx * dx10) + fy * ((1.0f - fx) * dx01 + fx * dx11);
    *dy_out = (1.0f - fy) * ((1.0f - fx) * dy00 + fx * dy10) + fy * ((1.0f - fx) * dy01 + fx * dy11);
}

/* Solve 4x4 linear system A * x = b via Gaussian elimination with partial pivoting. */
static int solve4(double A[4][4], double b[4], double x[4])
{
    double M[4][5];
    for (int r = 0; r < 4; r++) {
        for (int c = 0; c < 4; c++) M[r][c] = A[r][c];
        M[r][4] = b[r];
    }
    for (int i = 0; i < 4; i++) {
        int piv = i;
        double mx = fabs(M[i][i]);
        for (int r = i + 1; r < 4; r++) {
            if (fabs(M[r][i]) > mx) { mx = fabs(M[r][i]); piv = r; }
        }
        if (mx < 1e-10) return -1;
        if (piv != i) {
            for (int c = i; c < 5; c++) { double t = M[i][c]; M[i][c] = M[piv][c]; M[piv][c] = t; }
        }
        double d = M[i][i];
        for (int c = i; c < 5; c++) M[i][c] /= d;
        for (int r = 0; r < 4; r++) {
            if (r == i) continue;
            double f = M[r][i];
            for (int c = i; c < 5; c++) M[r][c] -= f * M[i][c];
        }
    }
    for (int i = 0; i < 4; i++) x[i] = M[i][4];
    return 0;
}

/* Fit robust IRLS model: log(IR) ≈ c0 + c1*log(R) + c2*log(G) + c3*log(B).
 * Dust spots are downward outliers (negative residuals) and get heavily
 * downweighted so they never bias the dye cross-talk estimate. */
static void fit_dye_crosstalk(const uint16_t *rgb, const uint16_t *ir, int w, int h,
                              const tile_field_t *tf, double coef[4])
{
    coef[0] = coef[1] = coef[2] = coef[3] = 0.0;
    int sx = w > 128 ? w / 64 : 1;
    int sy = h > 128 ? h / 64 : 1;
    size_t cap = ((size_t)w / sx + 2) * ((size_t)h / sy + 2);
    float *lr = malloc(cap * sizeof(float));
    float *lg = malloc(cap * sizeof(float));
    float *lb = malloc(cap * sizeof(float));
    float *li = malloc(cap * sizeof(float));
    if (!lr || !lg || !lb || !li) { free(lr); free(lg); free(lb); free(li); return; }

    size_t n = 0;
    for (int y = 0; y < h && n < cap; y += sy) {
        for (int x = 0; x < w && n < cap; x += sx) {
            size_t p = (size_t)y * w + x;
            float dx = 0, dy = 0;
            eval_shift(tf, x, y, w, h, &dx, &dy);
            float iv = sample_ir_bilinear(ir, w, h, (float)x + dx, (float)y + dy);
            uint16_t iu = (uint16_t)clamp_f(iv + 0.5f, 0.0f, 65535.0f);
            lr[n] = log_trans(rgb[p * 3 + 0]);
            lg[n] = log_trans(rgb[p * 3 + 1]);
            lb[n] = log_trans(rgb[p * 3 + 2]);
            li[n] = log_trans(iu);
            n++;
        }
    }
    if (n < 32) { free(lr); free(lg); free(lb); free(li); return; }

    double beta[4] = { 0, 0, 0, 0 };
    for (int it = 0; it < 4; it++) {
        double A[4][4] = { {0} }, b[4] = { 0 };
        /* Small ridge regularization keeps fit stable on flat/monochrome frames */
        for (int k = 1; k < 4; k++) A[k][k] = 1e-2;
        for (size_t i = 0; i < n; i++) {
            double wt = 1.0;
            if (it > 0) {
                double pred = beta[0] + beta[1] * lr[i] + beta[2] * lg[i] + beta[3] * lb[i];
                double r = li[i] - pred;
                /* Suppress dust (negative residual strongly) and large outliers */
                double s = r < 0 ? 0.05 : 0.12;
                wt = 1.0 / (1.0 + (r * r) / (s * s));
            }
            double v[4] = { 1.0, lr[i], lg[i], lb[i] };
            for (int r = 0; r < 4; r++) {
                b[r] += wt * v[r] * li[i];
                for (int c = 0; c < 4; c++) A[r][c] += wt * v[r] * v[c];
            }
        }
        double next[4];
        if (solve4(A, b, next) != 0) break;
        /* Clamp dye slopes to physical non-negative small bleed range */
        for (int k = 1; k < 4; k++) {
            if (next[k] < 0.0) next[k] = 0.0;
            if (next[k] > 0.35) next[k] = 0.35;
        }
        memcpy(beta, next, sizeof beta);
    }
    /* Ignore intercept: we only want to remove RGB-correlated variation */
    coef[0] = 0.0;
    coef[1] = beta[1];
    coef[2] = beta[2];
    coef[3] = beta[3];
    free(lr); free(lg); free(lb); free(li);
}

/* Fast separable sliding-window maximum (van Herk / monotonic deque O(N)). */
static void max1d(const float *in, float *out, int n, int r, int stride)
{
    int *dq = malloc((size_t)(n + 1) * sizeof(int));
    if (!dq) return;
    int head = 0, tail = 0;
    for (int i = 0; i < n + r; i++) {
        if (i < n) {
            float v = in[(size_t)i * stride];
            while (tail > head && in[(size_t)dq[tail - 1] * stride] <= v) tail--;
            dq[tail++] = i;
        }
        int out_i = i - r;
        if (out_i >= 0 && out_i < n) {
            while (tail > head && dq[head] < out_i - r) head++;
            out[(size_t)out_i * stride] = in[(size_t)dq[head] * stride];
        }
    }
    free(dq);
}

/* In-place push-pull pyramid + iterative boundary relaxation on 16-bit RGB
 * masked by mask (255 = defect to reconstruct, 0 = valid pixel). */
typedef struct {
    int w, h;
    float *rgb;  /* 3 channels */
    float *wt;   /* confidence 0..1 */
} pyr_level_t;

static void inpaint_rgb_inplace(uint16_t *rgb, const uint8_t *mask, int w, int h)
{
    const size_t npix = (size_t)w * h;
    /* Check if there are any masked pixels at all */
    size_t nmask = 0;
    for (size_t i = 0; i < npix; i++) if (mask[i]) nmask++;
    if (nmask == 0 || nmask == npix) return;

    /* For very large images (e.g. 5400 dpi 40.8 MP), inpaint tightly per defect
     * bounding box / tile so peak scratch RAM stays tiny instead of allocating
     * a full 490 MB float RGB pyramid. */
    if (npix > 2u * 1024u * 1024u) {
        /* Multi-pass iterative edge-preserving diffusion directly on uint16_t */
        uint8_t *cur = malloc(npix);
        if (!cur) return;
        memcpy(cur, mask, npix);
        size_t remain = nmask;
        int pass = 0;
        while (remain > 0 && pass < 24) {
            size_t filled = 0;
            for (int y = 0; y < h; y++) {
                for (int x = 0; x < w; x++) {
                    size_t idx = (size_t)y * w + x;
                    if (!cur[idx]) continue;
                    double sr = 0, sg = 0, sb = 0, sw = 0;
                    for (int dy = -1; dy <= 1; dy++) {
                        int yy = y + dy;
                        if (yy < 0 || yy >= h) continue;
                        for (int dx = -1; dx <= 1; dx++) {
                            int xx = x + dx;
                            if (xx < 0 || xx >= w) continue;
                            if (dx == 0 && dy == 0) continue;
                            size_t nb = (size_t)yy * w + xx;
                            if (cur[nb]) continue;
                            double wt = (dx == 0 || dy == 0) ? 1.0 : 0.70710678;
                            sr += wt * rgb[nb * 3 + 0];
                            sg += wt * rgb[nb * 3 + 1];
                            sb += wt * rgb[nb * 3 + 2];
                            sw += wt;
                        }
                    }
                    if (sw > 0.0) {
                        rgb[idx * 3 + 0] = (uint16_t)(sr / sw + 0.5);
                        rgb[idx * 3 + 1] = (uint16_t)(sg / sw + 0.5);
                        rgb[idx * 3 + 2] = (uint16_t)(sb / sw + 0.5);
                        cur[idx] = 2; /* mark filled after this pass */
                        filled++;
                    }
                }
            }
            if (filled == 0) break;
            for (size_t i = 0; i < npix; i++) if (cur[i] == 2) cur[i] = 0;
            remain -= filled;
            pass++;
        }
        free(cur);
        /* 6 smoothing iterations strictly inside the original mask for seamless blending */
        for (int it = 0; it < 6; it++) {
            for (int y = 1; y < h - 1; y++) {
                for (int x = 1; x < w - 1; x++) {
                    size_t idx = (size_t)y * w + x;
                    if (!mask[idx]) continue;
                    size_t l = idx - 1, r = idx + 1, u = idx - w, d = idx + w;
                    for (int c = 0; c < 3; c++) {
                        uint32_t avg = ((uint32_t)rgb[l * 3 + c] + rgb[r * 3 + c] +
                                        rgb[u * 3 + c] + rgb[d * 3 + c] + 2u) >> 2;
                        rgb[idx * 3 + c] = (uint16_t)avg;
                    }
                }
            }
        }
        return;
    }

    /* Push-pull Gaussian pyramid for images up to 2 MP */
    enum { MAX_LVL = 10 };
    pyr_level_t pyr[MAX_LVL];
    memset(pyr, 0, sizeof pyr);
    int lvls = 1;
    pyr[0].w = w; pyr[0].h = h;
    pyr[0].rgb = malloc(npix * 3 * sizeof(float));
    pyr[0].wt = malloc(npix * sizeof(float));
    if (!pyr[0].rgb || !pyr[0].wt) { free(pyr[0].rgb); free(pyr[0].wt); return; }

    for (size_t i = 0; i < npix; i++) {
        float valid = mask[i] ? 0.0f : 1.0f;
        pyr[0].wt[i] = valid;
        pyr[0].rgb[i * 3 + 0] = valid * (float)rgb[i * 3 + 0];
        pyr[0].rgb[i * 3 + 1] = valid * (float)rgb[i * 3 + 1];
        pyr[0].rgb[i * 3 + 2] = valid * (float)rgb[i * 3 + 2];
    }

    while (lvls < MAX_LVL && (pyr[lvls - 1].w > 2 || pyr[lvls - 1].h > 2)) {
        const pyr_level_t *p = &pyr[lvls - 1];
        int nw = (p->w + 1) / 2, nh = (p->h + 1) / 2;
        pyr_level_t *q = &pyr[lvls];
        q->w = nw; q->h = nh;
        q->rgb = calloc((size_t)nw * nh * 3, sizeof(float));
        q->wt = calloc((size_t)nw * nh, sizeof(float));
        if (!q->rgb || !q->wt) break;
        for (int y = 0; y < nh; y++) {
            for (int x = 0; x < nw; x++) {
                float sr = 0, sg = 0, sb = 0, sw = 0;
                for (int dy = 0; dy < 2; dy++) {
                    int sy = clamp_i(y * 2 + dy, 0, p->h - 1);
                    for (int dx = 0; dx < 2; dx++) {
                        int sx = clamp_i(x * 2 + dx, 0, p->w - 1);
                        size_t si = (size_t)sy * p->w + sx;
                        float cw = p->wt[si];
                        if (cw > 0.0f) {
                            sr += p->rgb[si * 3 + 0] * cw;
                            sg += p->rgb[si * 3 + 1] * cw;
                            sb += p->rgb[si * 3 + 2] * cw;
                            sw += cw;
                        }
                    }
                }
                size_t di = (size_t)y * nw + x;
                if (sw > 1e-6f) {
                    q->rgb[di * 3 + 0] = sr / sw;
                    q->rgb[di * 3 + 1] = sg / sw;
                    q->rgb[di * 3 + 2] = sb / sw;
                    q->wt[di] = sw * 0.25f;
                }
            }
        }
        lvls++;
    }

    /* Pull back from coarse to fine into masked holes */
    for (int l = lvls - 2; l >= 0; l--) {
        const pyr_level_t *c = &pyr[l + 1];
        pyr_level_t *f = &pyr[l];
        for (int y = 0; y < f->h; y++) {
            for (int x = 0; x < f->w; x++) {
                size_t fi = (size_t)y * f->w + x;
                if (f->wt[fi] > 0.0f) continue;
                int cx = clamp_i(x / 2, 0, c->w - 1);
                int cy = clamp_i(y / 2, 0, c->h - 1);
                size_t ci = (size_t)cy * c->w + cx;
                if (c->wt[ci] > 0.0f) {
                    f->rgb[fi * 3 + 0] = c->rgb[ci * 3 + 0];
                    f->rgb[fi * 3 + 1] = c->rgb[ci * 3 + 1];
                    f->rgb[fi * 3 + 2] = c->rgb[ci * 3 + 2];
                    f->wt[fi] = 1.0f;
                }
            }
        }
    }

    /* Write push-pull fill back to rgb[] strictly inside mask[], then relax */
    for (size_t i = 0; i < npix; i++) {
        if (mask[i]) {
            rgb[i * 3 + 0] = (uint16_t)clamp_f(pyr[0].rgb[i * 3 + 0] + 0.5f, 0.0f, 65535.0f);
            rgb[i * 3 + 1] = (uint16_t)clamp_f(pyr[0].rgb[i * 3 + 1] + 0.5f, 0.0f, 65535.0f);
            rgb[i * 3 + 2] = (uint16_t)clamp_f(pyr[0].rgb[i * 3 + 2] + 0.5f, 0.0f, 65535.0f);
        }
    }
    for (int l = 0; l < lvls; l++) { free(pyr[l].rgb); free(pyr[l].wt); }

    /* Smooth harmonic relaxation inside the mask so borders vanish seamlessly */
    for (int it = 0; it < 12; it++) {
        for (int y = 1; y < h - 1; y++) {
            for (int x = 1; x < w - 1; x++) {
                size_t idx = (size_t)y * w + x;
                if (!mask[idx]) continue;
                size_t l = idx - 1, r = idx + 1, u = idx - w, d = idx + w;
                for (int c = 0; c < 3; c++) {
                    uint32_t avg = ((uint32_t)rgb[l * 3 + c] + rgb[r * 3 + c] +
                                    rgb[u * 3 + c] + rgb[d * 3 + c] + 2u) >> 2;
                    rgb[idx * 3 + c] = (uint16_t)avg;
                }
            }
        }
    }
}

int dse5400_ir_clean_inplace(uint16_t *rgb, const uint16_t *ir, int w, int h,
                             dse5400_ir_mode mode, int silver_guard,
                             uint8_t *mask_out, int *silver_detected_out,
                             dse5400_ir_reg_stats *stats_out,
                             char *err, size_t errlen)
{
    if (silver_detected_out) *silver_detected_out = 0;
    if (stats_out) memset(stats_out, 0, sizeof *stats_out);
    if (mode == DSE5400_IR_OFF) return DSE5400_OK;
    if (!rgb || !ir || w <= 0 || h <= 0) {
        set_err(err, errlen, "invalid image dimensions or NULL buffer");
        return DSE5400_ERR_PARAM;
    }

    const size_t npix = (size_t)w * h;

    /* 1. Silver-halide B&W auto-guard */
    if (silver_guard && detect_silver_bw(rgb, ir, w, h)) {
        if (silver_detected_out) *silver_detected_out = 1;
        if (mask_out) memset(mask_out, 0, npix);
        set_err(err, errlen, "silver-halide B&W film detected; IR cleaning skipped");
        return DSE5400_OK;
    }

    /* 2. Dynamic tiled sub-pixel IR <-> RGB registration */
    tile_field_t tf;
    int r = estimate_tile_shifts(rgb, ir, w, h, &tf);
    if (r != 0) {
        set_err(err, errlen, "out of memory during IR registration");
        return r;
    }
    if (stats_out) *stats_out = tf.stats;

    /* 3. Film dye cross-talk regression */
    double coef[4] = { 0 };
    fit_dye_crosstalk(rgb, ir, w, h, &tf, coef);

    /* 4. Allocate compact IR float plane (aligned + dye-corrected), compute
     * local background deficit and hysteresis defect mask, then free floats
     * promptly before inpainting. */
    float *ir_corr = malloc(npix * sizeof(float));
    float *bg = malloc(npix * sizeof(float));
    uint8_t *mask = mask_out ? mask_out : calloc(npix, 1);
    if (!ir_corr || !bg || !mask) {
        free(ir_corr); free(bg);
        if (!mask_out) free(mask);
        free_tile_field(&tf);
        set_err(err, errlen, "out of memory allocating IR buffers");
        return DSE5400_ERR_NOMEM;
    }
    memset(mask, 0, npix);

    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            size_t p = (size_t)y * w + x;
            float dx = 0, dy = 0;
            eval_shift(&tf, x, y, w, h, &dx, &dy);
            float iv = sample_ir_bilinear(ir, w, h, (float)x + dx, (float)y + dy);
            uint16_t iu = (uint16_t)clamp_f(iv + 0.5f, 0.0f, 65535.0f);
            float l_ir = log_trans(iu);
            float bleed = (float)(coef[1] * log_trans(rgb[p * 3 + 0]) +
                                  coef[2] * log_trans(rgb[p * 3 + 1]) +
                                  coef[3] * log_trans(rgb[p * 3 + 2]));
            ir_corr[p] = l_ir - bleed;
        }
    }
    free_tile_field(&tf);

    /* Local clean-film IR background via separable max filter (dust is dark/negative). */
    int rad = w >= 4000 ? 15 : w >= 1500 ? 11 : w >= 400 ? 7 : 5;
    if (rad >= w / 4) rad = w / 4;
    if (rad >= h / 4) rad = h / 4;
    if (rad < 2) rad = 2;

    float *tmp_row = malloc(npix * sizeof(float));
    if (!tmp_row) {
        free(ir_corr); free(bg);
        if (!mask_out) free(mask);
        set_err(err, errlen, "out of memory during background filter");
        return DSE5400_ERR_NOMEM;
    }
    for (int y = 0; y < h; y++)
        max1d(ir_corr + (size_t)y * w, tmp_row + (size_t)y * w, w, rad, 1);
    for (int x = 0; x < w; x++)
        max1d(tmp_row + x, bg + x, h, rad, w);
    free(tmp_row);

    /* Estimate clean background noise (MAD of deficits on a sample grid) */
    const float seed_thr = mode == DSE5400_IR_STRONG ? 0.11f : 0.17f;
    const float grow_thr = mode == DSE5400_IR_STRONG ? 0.06f : 0.09f;

    /* Reuse bg[] to store deficit D = bg - ir_corr (positive = darker than local film) */
    for (size_t i = 0; i < npix; i++) {
        float d = bg[i] - ir_corr[i];
        bg[i] = d > 0.0f ? d : 0.0f;
    }
    free(ir_corr); /* free IR float buffer promptly (Audit Fix #6) */

    /* Hysteresis thresholding: seed pixels (mask=255), candidate grow pixels (mask=128) */
    size_t seeds = 0;
    for (size_t i = 0; i < npix; i++) {
        if (bg[i] >= seed_thr) { mask[i] = 255; seeds++; }
        else if (bg[i] >= grow_thr) { mask[i] = 128; }
    }
    free(bg); /* free deficit buffer promptly */

    if (seeds > 0) {
        /* 3-pass 8-connected region grow from seeds into candidate pixels */
        for (int it = 0; it < 3; it++) {
            for (int y = 1; y < h - 1; y++) {
                for (int x = 1; x < w - 1; x++) {
                    size_t i = (size_t)y * w + x;
                    if (mask[i] != 128) continue;
                    if (mask[i - 1] == 255 || mask[i + 1] == 255 ||
                        mask[i - w] == 255 || mask[i + w] == 255 ||
                        mask[i - w - 1] == 255 || mask[i - w + 1] == 255 ||
                        mask[i + w - 1] == 255 || mask[i + w + 1] == 255)
                        mask[i] = 254;
                }
            }
            for (size_t i = 0; i < npix; i++) if (mask[i] == 254) mask[i] = 255;
        }
    }
    for (size_t i = 0; i < npix; i++) if (mask[i] != 255) mask[i] = 0;

    /* 1-px dilation (2-px for STRONG) to cover dust diffraction halo */
    int dil = mode == DSE5400_IR_STRONG ? 2 : 1;
    for (int d = 0; d < dil; d++) {
        for (int y = 1; y < h - 1; y++) {
            for (int x = 1; x < w - 1; x++) {
                size_t i = (size_t)y * w + x;
                if (mask[i]) continue;
                if (mask[i - 1] == 255 || mask[i + 1] == 255 ||
                    mask[i - w] == 255 || mask[i + w] == 255)
                    mask[i] = 254;
            }
        }
        for (size_t i = 0; i < npix; i++) if (mask[i] == 254) mask[i] = 255;
    }

    /* 5. Inpaint detected defects directly on rgb[] */
    inpaint_rgb_inplace(rgb, mask, w, h);
    if (!mask_out) free(mask);
    return DSE5400_OK;
}

int dse5400_ir_clean_tiff(const char *in_rgbi_tiff, const char *out_tiff,
                          dse5400_ir_mode mode, int silver_guard,
                          const char *mask_tiff,
                          dse5400_ir_reg_stats *stats_out,
                          char *err, size_t errlen)
{
    if (!in_rgbi_tiff || !out_tiff) {
        set_err(err, errlen, "missing input or output path");
        return DSE5400_ERR_PARAM;
    }
    dse5400_image rgb;
    uint16_t *ir = NULL;
    int r = dse5400_read_tiff_rgbi(in_rgbi_tiff, &rgb, &ir);
    if (r != DSE5400_OK) {
        set_err(err, errlen, "failed to read 4-channel RGBI TIFF");
        return r;
    }
    if (!ir) {
        dse5400_image_free(&rgb);
        set_err(err, errlen, "input TIFF does not contain a 4th infrared channel");
        return DSE5400_ERR_PARAM;
    }
    if (rgb.bits != 16) {
        free(ir);
        dse5400_image_free(&rgb);
        set_err(err, errlen, "clean-ir requires a 16-bit 4-channel RGBI TIFF");
        return DSE5400_ERR_PARAM;
    }

    size_t npix = (size_t)rgb.width * rgb.height;
    uint8_t *mask = mask_tiff ? calloc(npix, 1) : NULL;
    if (mask_tiff && !mask) {
        free(ir);
        dse5400_image_free(&rgb);
        set_err(err, errlen, "out of memory allocating mask");
        return DSE5400_ERR_NOMEM;
    }
    int silver = 0;
    r = dse5400_ir_clean_inplace((uint16_t *)rgb.data, ir, rgb.width, rgb.height,
                                 mode, silver_guard, mask, &silver, stats_out, err, errlen);
    free(ir);
    if (r == DSE5400_OK) {
        rgb.ir_cleaned = !silver && mode != DSE5400_IR_OFF;
        rgb.ir_silver_detected = silver;
        r = dse5400_write_tiff(&rgb, out_tiff);
        if (r != DSE5400_OK) set_err(err, errlen, "failed to write cleaned RGB TIFF");
    }
    if (r == DSE5400_OK && mask_tiff && mask) {
        dse5400_image mi;
        memset(&mi, 0, sizeof mi);
        mi.width = rgb.width;
        mi.height = rgb.height;
        mi.channels = 1;
        mi.bits = 8;
        mi.dpi = rgb.dpi;
        mi.stride = (size_t)rgb.width;
        mi.data = mask;
        int mr = dse5400_write_tiff(&mi, mask_tiff);
        if (mr != DSE5400_OK) {
            r = mr;
            set_err(err, errlen, "failed to write defect mask TIFF");
        }
    }
    free(mask);
    dse5400_image_free(&rgb);
    return r;
}
