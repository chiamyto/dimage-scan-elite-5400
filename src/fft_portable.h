/*
 * Portable parallel-for and 2D float radix-2 FFT helpers.
 * Uses Grand Central Dispatch / Accelerate (vDSP) on Apple platforms and
 * pure C / pthread fallbacks on Linux (zero external dependencies).
 */
#ifndef DSE5400_FFT_PORTABLE_H
#define DSE5400_FFT_PORTABLE_H

#include <stddef.h>

/* Invoke fn(ctx, i) for i in [0, count). Uses dispatch_apply_f on Apple,
 * pthread worker pool or serial fallback on Linux. */
void dse5400_parallel_for(size_t count, void *ctx, void (*fn)(void *ctx, size_t idx));

/* Opaque 2D float radix-2 FFT plan matching Apple vDSP_fft2d_zip scaling:
 *   inverse == 0: X[k] = sum x[n] * exp(-2*pi*i*k*n/N)   (unscaled)
 *   inverse != 0: x[n] = sum X[k] * exp(+2*pi*i*k*n/N)   (unscaled; caller divides by W*H)
 */
typedef struct dse5400_fft2d dse5400_fft2d_t;

dse5400_fft2d_t *dse5400_fft2d_create(int log2n_max);
void             dse5400_fft2d_destroy(dse5400_fft2d_t *plan);
void             dse5400_fft2d_zip(const dse5400_fft2d_t *plan, float *re, float *im,
                                   int log2w, int log2h, int inverse);

#endif
