/** @file spindle_dsp.h
 * Portable feature extraction; buffers belong to one diagnostic service.
 */
#ifndef SPINDLE_DSP_H
#define SPINDLE_DSP_H
#include <stdint.h>
/** @brief Extract ten features, modifying input arrays to remove DC.
 * @param[in,out] x 512 finite X acceleration samples in g.
 * @param[in,out] y 512 finite Y acceleration samples in g.
 * @param[in] pulses Hall count over precisely 2.048 seconds.
 * @param[out] rpm Estimated speed in RPM.
 * @param[out] features Ten features in model order; current is nominal amperes.
 * @return true on finite extraction with nonzero RPM evidence; false otherwise.
 * @note Non-reentrant; invokes the platform float FFT seam four times.
 */
bool spindle_dsp_extract(float *x, float *y, uint32_t pulses, int64_t span_us, float *rpm, float features[10]);
#endif
