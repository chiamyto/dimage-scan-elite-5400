/* image helpers shared by deblur and enhance (imgops.c) */
#ifndef DSE5400_IMGOPS_H
#define DSE5400_IMGOPS_H

#include "dse5400.h"
#include "fft_portable.h"

#ifdef __APPLE__
#include <dispatch/dispatch.h>
typedef dispatch_semaphore_t io_lock_t;
static inline io_lock_t io_lock_create(void) { return dispatch_semaphore_create(1); }
static inline void io_lock_wait(io_lock_t l) { dispatch_semaphore_wait(l, DISPATCH_TIME_FOREVER); }
static inline void io_lock_signal(io_lock_t l) { dispatch_semaphore_signal(l); }
static inline void io_lock_destroy(io_lock_t l) { if (l) dispatch_release(l); }
#else
#include <pthread.h>
#include <stdlib.h>
typedef pthread_mutex_t *io_lock_t;
static inline io_lock_t io_lock_create(void)
{
    pthread_mutex_t *m = malloc(sizeof *m);
    if (m) pthread_mutex_init(m, NULL);
    return m;
}
static inline void io_lock_wait(io_lock_t l) { if (l) pthread_mutex_lock(l); }
static inline void io_lock_signal(io_lock_t l) { if (l) pthread_mutex_unlock(l); }
static inline void io_lock_destroy(io_lock_t l)
{
    if (l) { pthread_mutex_destroy(l); free(l); }
}
#endif

static inline int io_mirror(int i, int n)
{
    while (i < 0 || i >= n) i = i < 0 ? -i - 1 : 2 * n - i - 1;
    return i;
}

/* sample c of pixel (x, y), 0..1 (float: as stored) */
static inline float io_sample(const dse5400_image *im, int x, int y, int c)
{
    const uint8_t *row = im->data + (size_t)y * im->stride;
    const size_t i = (size_t)x * im->channels + c;
    return im->bits == 8 ? row[i] / 255.0f : im->bits == 16 ? ((const uint16_t *)row)[i] / 65535.0f
                                                            : ((const float *)row)[i];
}

static inline void io_put(dse5400_image *im, int x, int y, int c, float v)
{
    uint8_t *row = im->data + (size_t)y * im->stride;
    const size_t i = (size_t)x * im->channels + c;
    if (im->bits == 32) { ((float *)row)[i] = v > 0 ? v : 0; return; }
    v = v < 0 ? 0 : v > 1 ? 1 : v;
    if (im->bits == 16) ((uint16_t *)row)[i] = (uint16_t)(v * 65535.0f + 0.5f);
    else row[i] = (uint8_t)(v * 255.0f + 0.5f);
}

int  io_cmp_f(const void *a, const void *b);
int  io_gauss_blur(const float *in, float *out, int w, int h, double s);
void io_median5(const float *in, float *out, int w, int h);
int  io_minmax_filter(const float *in, float *out, int w, int h, int r, int want_max);
void io_tile_load(const float *p, int w, int h, int x0, int y0, int n, float *out);
void io_tile_blend(float *acc, float *wsum, int w, int h, int x0, int y0, int n, int pad, const float *t,
                   io_lock_t lock);

#endif
