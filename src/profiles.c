/*
 * Built-in calibration profiles for the Minolta DiMAGE Scan Elite 5400.
 *
 * Dual IV 3200 dpi measurements are intentionally NOT carried over here so
 * the 5400 driver never applies wrong optical MTF or sensor-noise curves.
 * Measure your own unit with:
 *   dse5400 research mtf
 *   dse5400 research grain
 *   dse5400 research noise
 */
#include "dse5400_internal.h"

const char dse5400i_default_mtf_1x[] =
    "# dse5400 scanner MTF: uncalibrated until measured on Elite 5400 hardware\n";

const char dse5400i_default_mtf_multi[] =
    "# dse5400 scanner MTF (multi-sampled): uncalibrated until measured on Elite 5400 hardware\n";

const char dse5400i_default_noise[] =
    "# dse5400 sensor noise: uncalibrated until measured on Elite 5400 hardware\n";
