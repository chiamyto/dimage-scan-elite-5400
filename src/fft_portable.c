/*
 * Portable parallel-for and 2D float radix-2 FFT helpers.
 * Uses Grand Central Dispatch / Accelerate (vDSP) on Apple platforms and
 * pure C / pthread fallbacks on Linux (zero external dependencies).
 */
#include "fft_portable.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#ifdef __APPLE__
#include <Accelerate/Accelerate.h>
#include <dispatch/dispatch.h>

struct dse5400_fft2d {
    FFTSetup setup;
    int log2n_max;
};

typedef struct { void *ctx; void (*fn)(void *, size_t); } pctx_t;

static void pfor_cb(void *p, size_t i)
{
    pctx_t *c = (pctx_t *)p;
    c->fn(c->ctx, i);
}

void dse5400_parallel_for(size_t count, void *ctx, void (*fn)(void *ctx, size_t idx))
{
    if (!fn || count == 0) return;
    if (count == 1) { fn(ctx, 0); return; }
    pctx_t pc = { ctx, fn };
    dispatch_apply_f(count, dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0), &pc, pfor_cb);
}

dse5400_fft2d_t *dse5400_fft2d_create(int log2n_max)
{
    if (log2n_max < 1) log2n_max = 1;
    dse5400_fft2d_t *plan = calloc(1, sizeof *plan);
    if (!plan) return NULL;
    plan->log2n_max = log2n_max;
    plan->setup = vDSP_create_fftsetup((vDSP_Length)log2n_max, kFFTRadix2);
    if (!plan->setup) { free(plan); return NULL; }
    return plan;
}

void dse5400_fft2d_destroy(dse5400_fft2d_t *plan)
{
    if (!plan) return;
    if (plan->setup) vDSP_destroy_fftsetup(plan->setup);
    free(plan);
}

void dse5400_fft2d_zip(const dse5400_fft2d_t *plan, float *re, float *im,
                       int log2w, int log2h, int inverse)
{
    if (!plan || !plan->setup || !re || !im) return;
    DSPSplitComplex z = { re, im };
    vDSP_fft2d_zip(plan->setup, &z, 1, 0,
                   (vDSP_Length)log2w, (vDSP_Length)log2h,
                   inverse ? FFT_INVERSE : FFT_FORWARD);
}

#else /* !__APPLE__ */

#include <pthread.h>

struct dse5400_fft2d {
    int log2n_max;
    size_t max_n;
    float **tw_re;
    float **tw_im;
};

/* C-compatible parallel-for (bounded pthread pool, serial for tiny counts) */
typedef struct {
    void *ctx;
    void (*fn)(void *, size_t);
    size_t start;
    size_t end;
} worker_arg_t;

static void *worker_run(void *arg)
{
    worker_arg_t *w = (worker_arg_t *)arg;
    for (size_t i = w->start; i < w->end; i++)
        w->fn(w->ctx, i);
    return NULL;
}

void dse5400_parallel_for(size_t count, void *ctx, void (*fn)(void *ctx, size_t idx))
{
    if (!fn || count == 0) return;
    if (count < 4) {
        for (size_t i = 0; i < count; i++) fn(ctx, i);
        return;
    }
    size_t nthr = 4;
    if (nthr > count) nthr = count;
    pthread_t th[4];
    worker_arg_t args[4];
    size_t created = 0;
    size_t base = count / nthr;
    size_t rem = count % nthr;
    size_t cur = 0;
    for (size_t t = 0; t < nthr; t++) {
        size_t len = base + (t < rem ? 1 : 0);
        args[t].ctx = ctx;
        args[t].fn = fn;
        args[t].start = cur;
        args[t].end = cur + len;
        cur += len;
        if (t == 0) {
            continue; /* run slice 0 on calling thread */
        }
        if (pthread_create(&th[t], NULL, worker_run, &args[t]) == 0) {
            created |= (size_t)1 << t;
        } else {
            worker_run(&args[t]);
        }
    }
    worker_run(&args[0]);
    for (size_t t = 1; t < nthr; t++) {
        if (created & ((size_t)1 << t))
            pthread_join(th[t], NULL);
    }
}

dse5400_fft2d_t *dse5400_fft2d_create(int log2n_max)
{
    if (log2n_max < 1) log2n_max = 1;
    if (log2n_max > 16) return NULL;
    dse5400_fft2d_t *plan = calloc(1, sizeof *plan);
    if (!plan) return NULL;
    plan->log2n_max = log2n_max;
    plan->max_n = (size_t)1 << log2n_max;
    plan->tw_re = calloc((size_t)(log2n_max + 1), sizeof(float *));
    plan->tw_im = calloc((size_t)(log2n_max + 1), sizeof(float *));
    if (!plan->tw_re || !plan->tw_im) {
        dse5400_fft2d_destroy(plan);
        return NULL;
    }
    for (int s = 1; s <= log2n_max; s++) {
        size_t m = (size_t)1 << s;
        size_t half = m >> 1;
        plan->tw_re[s] = malloc(half * sizeof(float));
        plan->tw_im[s] = malloc(half * sizeof(float));
        if (!plan->tw_re[s] || !plan->tw_im[s]) {
            dse5400_fft2d_destroy(plan);
            return NULL;
        }
        for (size_t k = 0; k < half; k++) {
            double ang = -2.0 * M_PI * (double)k / (double)m;
            plan->tw_re[s][k] = (float)cos(ang);
            plan->tw_im[s][k] = (float)sin(ang);
        }
    }
    return plan;
}

void dse5400_fft2d_destroy(dse5400_fft2d_t *plan)
{
    if (!plan) return;
    if (plan->tw_re) {
        for (int s = 0; s <= plan->log2n_max; s++) free(plan->tw_re[s]);
        free(plan->tw_re);
    }
    if (plan->tw_im) {
        for (int s = 0; s <= plan->log2n_max; s++) free(plan->tw_im[s]);
        free(plan->tw_im);
    }
    free(plan);
}

static void fft1d(const dse5400_fft2d_t *plan, float *re, float *im, int log2n, int inverse)
{
    const size_t n = (size_t)1 << log2n;
    /* bit-reversal permutation */
    for (size_t i = 1, j = 0; i < n; i++) {
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            float tr = re[i]; re[i] = re[j]; re[j] = tr;
            float ti = im[i]; im[i] = im[j]; im[j] = ti;
        }
    }
    const float sign = inverse ? -1.0f : 1.0f;
    for (int s = 1; s <= log2n; s++) {
        size_t m = (size_t)1 << s;
        size_t half = m >> 1;
        const float *wr_tab = plan->tw_re[s];
        const float *wi_tab = plan->tw_im[s];
        for (size_t k = 0; k < n; k += m) {
            for (size_t j = 0; j < half; j++) {
                float wr = wr_tab[j];
                float wi = sign * wi_tab[j];
                size_t i0 = k + j;
                size_t i1 = i0 + half;
                float tr = wr * re[i1] - wi * im[i1];
                float ti = wr * im[i1] + wi * re[i1];
                float ur = re[i0];
                float ui = im[i0];
                re[i0] = ur + tr;
                im[i0] = ui + ti;
                re[i1] = ur - tr;
                im[i1] = ui - ti;
            }
        }
    }
}

void dse5400_fft2d_zip(const dse5400_fft2d_t *plan, float *re, float *im,
                       int log2w, int log2h, int inverse)
{
    if (!plan || !re || !im || log2w < 0 || log2h < 0) return;
    if (log2w > plan->log2n_max || log2h > plan->log2n_max) return;
    const size_t w = (size_t)1 << log2w;
    const size_t h = (size_t)1 << log2h;
    if (log2w > 0) {
        for (size_t y = 0; y < h; y++)
            fft1d(plan, re + y * w, im + y * w, log2w, inverse);
    }
    if (log2h > 0) {
        float *col_r = malloc(h * sizeof(float));
        float *col_i = malloc(h * sizeof(float));
        if (!col_r || !col_i) { free(col_r); free(col_i); return; }
        for (size_t x = 0; x < w; x++) {
            for (size_t y = 0; y < h; y++) {
                col_r[y] = re[y * w + x];
                col_i[y] = im[y * w + x];
            }
            fft1d(plan, col_r, col_i, log2h, inverse);
            for (size_t y = 0; y < h; y++) {
                re[y * w + x] = col_r[y];
                im[y * w + x] = col_i[y];
            }
        }
        free(col_r);
        free(col_i);
    }
}

#endif /* __APPLE__ */
