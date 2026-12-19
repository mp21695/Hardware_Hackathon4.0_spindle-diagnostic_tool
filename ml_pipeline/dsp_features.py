"""
Real-Time Digital Signal Processing (DSP) Core for Spindle Condition Diagnostics
--------------------------------------------------------------------------------
Segregates Synchronous (shaft-locked 1x, 2x, 3x, 4x) and Non-Synchronous
(bearing BPFO/BPFI impacts, chatter, rubbing) vibration signatures using:
  1. Band-Pass Filter A (Synchronous Band: 1.5 - 38 Hz @ 250 Hz, 2nd-order Butterworth)
  2. Band-Pass Filter B (Non-Synchronous HF Band: 40 - 115 Hz @ 250 Hz, 2nd-order Butterworth)
  3. 512-point Hann-windowed FFT + Harmonic Product Spectrum (HPS) RPM tracking
  4. Synchronous Comb Segregation vs. Non-Synchronous Residual Energy Ratio

Exact same biquad SOS filter coefficients are exported into `spindle_model.h`
so the Glyph C3 (ESP32-C3) executes identical DSP in C++.
"""

from __future__ import annotations

import numpy as np
from scipy.signal import butter, sosfilt

FS = 250.0             # Sampling frequency (Hz) - ideal for BO motor (100-350 RPM)
N_SAMPLES = 512        # 2.048 s window -> 0.4883 Hz/bin (~29 RPM resolution)
FREQ_RES = FS / N_SAMPLES

# Band-pass definitions (Hz)
SYNC_LOW_HZ = 1.5      # Strips DC & ultra-low tilt drift
SYNC_HIGH_HZ = 38.0    # Covers 1x..4x up to ~570 RPM
HF_LOW_HZ = 40.0       # Above synchronous 1x..4x for BO motor -> pure non-sync band
HF_HIGH_HZ = 115.0     # Below 125 Hz Nyquist

# Precomputed 2nd-order Butterworth band-pass SOS (2 cascaded biquads each)
SOS_SYNC = butter(2, [SYNC_LOW_HZ, SYNC_HIGH_HZ], btype="bandpass", fs=FS, output="sos")
SOS_HF = butter(2, [HF_LOW_HZ, HF_HIGH_HZ], btype="bandpass", fs=FS, output="sos")

HANN_WINDOW = np.hanning(N_SAMPLES)

FEATURE_NAMES = [
    "vib_rms",         # f0: Overall AC radial RMS
    "peak_1x",         # f1: Synchronous 1x peak (Imbalance)
    "peak_2x",         # f2: Synchronous 2x peak (Looseness / misalignment)
    "peak_3x4x",       # f3: Combined synchronous 3x + 4x harmonics (Looseness)
    "harmonic_ratio",  # f4: (2x + 3x + 4x) / 1x (Looseness vs Imbalance)
    "nonsync_ratio",   # f5: Non-synchronous spectral energy / total energy (Bearing/Chatter)
    "hf_rms",          # f6: Band-pass filtered (40-115 Hz) non-sync RMS (Bearing/Rub)
    "hf_kurtosis",     # f7: Band-pass filtered (40-115 Hz) kurtosis (Hidden impacts!)
    "hf_crest",        # f8: Band-pass filtered (40-115 Hz) crest factor (Sharp shocks)
    "motor_current",   # f9: Mean motor current above zero offset (Operating load)
]

CLASS_MAP = {
    0: "NORMAL",
    1: "IMBALANCE",
    2: "LOOSENESS",
}


def biquad_cascade_filter(x: np.ndarray, sos: np.ndarray) -> np.ndarray:
    """Apply SOS biquad cascade (exact match to C++ Direct Form II Transposed)."""
    return sosfilt(sos, x)


def extract_features_from_waveform(
    ax: np.ndarray,
    ay: np.ndarray,
    motor_current: float,
    rpm_hint: float | None = None,
) -> tuple[float, np.ndarray]:
    """
    Process one 512-sample radial accelerometer window (ax, ay @ 250 Hz) + mean current.
    Returns (estimated_rpm, features[10]).
    """
    # 1. Remove DC gravity offset
    ax_ac = ax - np.mean(ax)
    ay_ac = ay - np.mean(ay)

    # Overall AC radial RMS
    vib_rms = float(np.sqrt(np.mean(ax_ac**2 + ay_ac**2)))

    # 2. Digital Band-Pass Segregation
    #    Path A: Synchronous band (1.5 - 38 Hz)
    ax_sync = biquad_cascade_filter(ax_ac, SOS_SYNC)
    ay_sync = biquad_cascade_filter(ay_ac, SOS_SYNC)

    #    Path B: High-Frequency Non-Synchronous band (40 - 115 Hz)
    #    Completely strips out 1x..4x shaft vibration so bearing impacts pop out!
    ax_hf = biquad_cascade_filter(ax_ac, SOS_HF)
    ay_hf = biquad_cascade_filter(ay_ac, SOS_HF)

    # Trim first 32 samples of filter transient when computing HF impulse stats
    hf_mag = np.sqrt(ax_hf[32:] ** 2 + ay_hf[32:] ** 2)
    hf_rms = float(np.sqrt(np.mean(ax_hf[32:] ** 2 + ay_hf[32:] ** 2)) + 1e-6)
    hf_peak = float(np.max(hf_mag))
    hf_crest = hf_peak / hf_rms

    # Kurtosis on band-passed X+Y signed wave (sensitive to sharp periodic shocks)
    hf_comb = ax_hf[32:] + ay_hf[32:]
    hf_std = float(np.std(hf_comb) + 1e-6)
    hf_kurtosis = float(np.mean(((hf_comb - np.mean(hf_comb)) / hf_std) ** 4))

    # 3. Full-band FFT for Synchronous vs Non-Synchronous spectral energy segregation
    #    (Use full AC signal so non-sync energy includes both sub/inter-harmonics AND HF!)
    spec_x = np.abs(np.fft.rfft(ax_ac * HANN_WINDOW)) * (2.0 / N_SAMPLES)
    spec_y = np.abs(np.fft.rfft(ay_ac * HANN_WINDOW)) * (2.0 / N_SAMPLES)
    P = np.sqrt(spec_x**2 + spec_y**2)

    # Also compute band-passed synchronous spectrum for super clean HPS RPM lock
    sync_x = np.abs(np.fft.rfft(ax_sync * HANN_WINDOW)) * (2.0 / N_SAMPLES)
    sync_y = np.abs(np.fft.rfft(ay_sync * HANN_WINDOW)) * (2.0 / N_SAMPLES)
    P_sync = np.sqrt(sync_x**2 + sync_y**2)

    # 4. Harmonic Product Spectrum (HPS) RPM estimation in 1.5 - 10.0 Hz (90 - 600 RPM)
    if rpm_hint is not None and rpm_hint > 60.0:
        f_1x = rpm_hint / 60.0
        k_1x = int(round(f_1x / FREQ_RES))
    else:
        k_min = max(3, int(round(1.5 / FREQ_RES)))
        k_max = min(len(P_sync) // 4, int(round(10.0 / FREQ_RES)))
        best_k = k_min
        best_score = -1.0
        for k in range(k_min, k_max + 1):
            score = P_sync[k] + 0.50 * P_sync[2 * k] + 0.25 * P_sync[3 * k]
            if score > best_score:
                best_score = score
                best_k = k
        k_1x = best_k
        f_1x = k_1x * FREQ_RES

    rpm_est = f_1x * 60.0

    # 5. Synchronous Comb Extraction (1x, 2x, 3x, 4x +/- 2 bins)
    def harmonic_peak(mult: int, half_bw: int = 2) -> float:
        center = mult * k_1x
        lo = max(1, center - half_bw)
        hi = min(len(P_sync) - 1, center + half_bw)
        return float(np.max(P_sync[lo : hi + 1]))

    p1x = harmonic_peak(1)
    p2x = harmonic_peak(2)
    p3x = harmonic_peak(3)
    p4x = harmonic_peak(4)
    p3x4x = p3x + p4x
    harmonic_ratio = (p2x + p3x + p4x) / (p1x + 1e-4)

    # 6. Synchronous vs Non-Synchronous Energy Segregation across full spectrum (bins >= 3)
    power = P**2
    sync_mask = np.zeros(len(P), dtype=bool)
    for mult in (1, 2, 3, 4):
        center = mult * k_1x
        lo = max(3, center - 2)
        hi = min(len(P) - 1, center + 2)
        sync_mask[lo : hi + 1] = True

    e_total = float(np.sum(power[3:]) + 1e-9)
    e_sync = float(np.sum(power[sync_mask]))
    e_nonsync = max(0.0, e_total - e_sync)
    nonsync_ratio = e_nonsync / e_total

    feats = np.array(
        [
            vib_rms,
            p1x,
            p2x,
            p3x4x,
            harmonic_ratio,
            nonsync_ratio,
            hf_rms,
            hf_kurtosis,
            hf_crest,
            float(motor_current),
        ],
        dtype=np.float64,
    )
    return rpm_est, feats


if __name__ == "__main__":
    print("SOS_SYNC (1.5 - 38 Hz @ 250 Hz):\n", SOS_SYNC)
    print("\nSOS_HF (40 - 115 Hz @ 250 Hz):\n", SOS_HF)
