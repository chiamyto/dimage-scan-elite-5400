/*
 * Open-source infrared (IR) dust & scratch cleaning for Elite 5400 RGBI scans.
 *
 * Operates in-place on 16-bit interleaved RGB plus a compact 8-bit defect mask
 * (~40.8 MB at 5400 dpi), freeing IR float scratch buffers promptly.  Uses
 * dynamic piecewise/tiled sub-pixel IR<->RGB registration via sr_tile_shift()
 * and includes a silver-halide B&W auto-guard (IR/visible density correlation).
 */
#ifndef DSE5400_IR_CLEAN_H
#define DSE5400_IR_CLEAN_H

#include "dse5400.h"

/* Clean 16-bit interleaved RGB (w * h * 3 uint16_t) in-place using a 16-bit
 * IR plane (w * h uint16_t).
 *   mode               : DSE5400_IR_OFF (no-op), NORMAL, or STRONG
 *   silver_guard       : 1 to auto-detect silver B&W film and skip cleaning
 *   mask_out           : optional w * h uint8_t buffer (0 clean, 255 defect)
 *   silver_detected_out: optional output set to 1 if silver guard triggered
 *   stats_out          : optional tiled IR<->RGB registration stats
 * Returns DSE5400_OK (0) or negative dse5400_status. */
int dse5400_ir_clean_inplace(uint16_t *rgb, const uint16_t *ir, int w, int h,
                             dse5400_ir_mode mode, int silver_guard,
                             uint8_t *mask_out, int *silver_detected_out,
                             dse5400_ir_reg_stats *stats_out,
                             char *err, size_t errlen);

/* Offline helper: read a 4-channel 16-bit RGBI TIFF, run IR cleaning, write
 * 3-channel cleaned RGB TIFF (preserving ICC profile if present) and optional
 * 8-bit grayscale mask TIFF. */
int dse5400_ir_clean_tiff(const char *in_rgbi_tiff, const char *out_tiff,
                          dse5400_ir_mode mode, int silver_guard,
                          const char *mask_tiff,
                          dse5400_ir_reg_stats *stats_out,
                          char *err, size_t errlen);

#endif
