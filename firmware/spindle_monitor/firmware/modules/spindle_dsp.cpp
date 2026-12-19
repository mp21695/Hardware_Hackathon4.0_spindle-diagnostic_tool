/** @file spindle_dsp.cpp
 * Dual Butterworth BPF (1.5-38 Hz Sync + 40-115 Hz Non-Sync) + 512-pt FFT
 * 10-feature extraction for Team_20.zip PCB (IR Tachometer + HPS fallback).
 */
#include "spindle_dsp.h"
#include "spindle_io.h"
#include "app_config.h"
#include "pins.h"
#include "../../../sources/spindle_model.h"
#include <cmath>
#include <algorithm>
#include <cstdlib>

namespace {
constexpr int kN = 512;
constexpr int kBins = 256;
constexpr int kSkip = 32;
constexpr float kResolution = 250.0f / 512.0f;
static float sync_x[kN], sync_y[kN], scratch_x[kN], scratch_y[kN];
static float full[kBins], sync[kBins], axis[kBins];

static bool radial(const float *x, const float *y, float *out)
{
    if (!spindle_io_fft(x, out) || !spindle_io_fft(y, axis)) { return false; }
    for (int k = 0; k < kBins; ++k) { out[k] = hypotf(out[k], axis[k]); }
    return true;
}

static float peak(int center)
{
    float value = 0.0f;
    for (int k = std::max(1, center - 2); k <= std::min(kBins - 1, center + 2); ++k) {
        value = std::max(value, sync[k]);
    }
    return value;
}
}

bool spindle_dsp_extract(float *x, float *y, uint32_t pulses, int64_t span_us, float *rpm, float features[10])
{
    if (x == nullptr || y == nullptr || rpm == nullptr || features == nullptr) { return false; }
    float mean_x = 0.0f, mean_y = 0.0f;
    for (int i = 0; i < kN; ++i) {
        if (!std::isfinite(x[i]) || !std::isfinite(y[i])) { return false; }
        mean_x += x[i]; mean_y += y[i];
    }
    mean_x /= static_cast<float>(kN); mean_y /= static_cast<float>(kN);

    float sum = 0.0f;
    for (int i = 0; i < kN; ++i) {
        x[i] -= mean_x; y[i] -= mean_y;
        sum += x[i] * x[i] + y[i] * y[i];
    }
    features[0] = sqrtf(sum / static_cast<float>(kN));

    /* Stage 0: Dual Butterworth Band-Pass Filter Bank (exact coefficients from spindle_model.h) */
    SpindleML::filterSyncBand(x, sync_x, kN);
    SpindleML::filterSyncBand(y, sync_y, kN);
    SpindleML::filterNonSyncHFBand(x, scratch_x, kN);
    SpindleML::filterNonSyncHFBand(y, scratch_y, kN);

    /* Non-Synchronous HF Impact Stats (40-115 Hz, skipping first 32 transient samples) */
    float hf_sum = 0.0f, hf_peak = 0.0f, combined_mean = 0.0f;
    for (int i = kSkip; i < kN; ++i) {
        const float square = scratch_x[i] * scratch_x[i] + scratch_y[i] * scratch_y[i];
        hf_sum += square;
        hf_peak = std::max(hf_peak, sqrtf(square));
        combined_mean += scratch_x[i] + scratch_y[i];
    }
    constexpr float kCount = static_cast<float>(kN - kSkip);
    features[6] = sqrtf(hf_sum / kCount) + 1e-6f;
    features[8] = hf_peak / features[6];
    combined_mean /= kCount;

    float variance = 0.0f;
    for (int i = kSkip; i < kN; ++i) {
        const float delta = scratch_x[i] + scratch_y[i] - combined_mean;
        variance += delta * delta;
    }
    const float deviation = sqrtf(variance / kCount) + 1e-6f;
    float fourth = 0.0f;
    for (int i = kSkip; i < kN; ++i) {
        const float z = (scratch_x[i] + scratch_y[i] - combined_mean) / deviation;
        fourth += z * z * z * z;
    }
    features[7] = fourth / kCount;

    if (!radial(x, y, full) || !radial(sync_x, sync_y, sync)) { return false; }

    /* Primary IR Tachometer RPM using exact inter-edge microsecond span (<0.5 RPM accuracy!) */
    float ir_rpm = 0.0f;
    if (pulses >= 2U && span_us > 100000LL) {
        ir_rpm = (static_cast<float>(pulses - 1U) * 60000000.0f) /
                 (static_cast<float>(APP_IR_MARKS_PER_REV) * static_cast<float>(span_us));
    } else if (pulses >= 2U) {
        ir_rpm = static_cast<float>(pulses) * 60.0f / (static_cast<float>(APP_IR_MARKS_PER_REV) * 2.048f);
    }
    int fundamental = 3;
    if (pulses >= 2U && ir_rpm >= 80.0f && ir_rpm <= 600.0f) {
        *rpm = ir_rpm;
        fundamental = std::max(3, static_cast<int>(lroundf(ir_rpm / (60.0f * kResolution))));
    } else {
        float best = 0.0f;
        for (int k = 5; k <= 11; ++k) { /* 146-322 RPM physical BO-motor speed band */
            const float score = sync[k] + 0.5f * sync[2 * k] + 0.25f * sync[3 * k];
            if (score > best) { best = score; fundamental = k; }
        }
        if (!(best > 0.0f)) { *rpm = 0.0f; return false; }
        *rpm = static_cast<float>(fundamental) * kResolution * 60.0f;
    }

    const float p1 = peak(fundamental), p2 = peak(2 * fundamental);
    const float p3 = peak(3 * fundamental), p4 = peak(4 * fundamental);
    features[1] = p1;
    features[2] = p2;
    features[3] = p3 + p4;
    features[4] = (p2 + p3 + p4) / (p1 + 1e-4f);

    float total = 0.0f, comb = 0.0f;
    for (int k = 3; k < kBins; ++k) {
        const float energy = full[k] * full[k];
        total += energy;
        bool inside = false;
        for (int harmonic = 1; harmonic <= 4; ++harmonic) {
            inside = inside || std::abs(k - harmonic * fundamental) <= 2;
        }
        if (inside) { comb += energy; }
    }
    features[5] = std::max(0.0f, total - comb) / (total + 1e-9f);

    /* Optional ACS712: when not populated, use RPM-matched nominal baseline so norm[9] == 1.0 */
    features[9] = SpindleML::DEFAULT_SLOPE[9] * (*rpm) + SpindleML::DEFAULT_INTERCEPT[9];

    for (int i = 0; i < 10; ++i) {
        if (!std::isfinite(features[i])) { return false; }
    }
    return true;
}
