"""
True Time-Domain Synthetic Waveform Generator for Spindle Diagnostics (3-Class)
-------------------------------------------------------------------------------
Synthesizes realistic 250 Hz 2-axis accelerometer waveforms (ax[n], ay[n],
512 samples = 2.048 s) + ACS712 motor current + IR tachometer RPM (+/- 2 RPM),
and runs every waveform through our real DSP pipeline (`dsp_features.py`:
Dual Butterworth Band-Pass Filter Bank + FFT + Sync/Non-Sync Energy Segregation).

Physical Classes (aligned to BO-motor benchtop rig — no bearing class):
  0 = NORMAL (healthy_idle + healthy_load):
        Small residual 1x + faint 2x + gearbox noise; cutting load raises ACS712 current.
  1 = IMBALANCE (mild 0.5x & severe 1.0x):
        Strong synchronous 1x sinusoid scaling with speed^2 (centrifugal F = m*w^2*r).
  2 = LOOSENESS (mild to severe):
        Strong synchronous 2x, 3x, 4x harmonics from loose motor mount bolts.
 -1 = UNSEEN_ANOMALY (OOD test only):
        Non-synchronous high-frequency rubbing/impacts & chatter -> caught by
        Stage 1 Anomaly Gate (40-115 Hz BPF) as `CAUSE UNKNOWN`!
"""

from __future__ import annotations

from pathlib import Path
import numpy as np
import pandas as pd

from dsp_features import (
    CLASS_MAP,
    FEATURE_NAMES,
    FS,
    N_SAMPLES,
    extract_features_from_waveform,
)


def synthesize_window_waveform(
    rng: np.random.Generator,
    rpm: float,
    condition: str,
    severity: float,
    run_gain: float,
) -> tuple[np.ndarray, np.ndarray, float]:
    """Generate one 512-sample (2.048 s) raw radial accelerometer window + ACS712 current."""
    t = np.arange(N_SAMPLES) / FS
    f1 = rpm / 60.0  # Fundamental shaft frequency (Hz), ~2.5 - 5.0 Hz for BO motor
    s = rpm / 220.0  # Speed scale factor around nominal 220 RPM

    ph1 = rng.uniform(0, 2 * np.pi)
    ph2 = rng.uniform(0, 2 * np.pi)
    ph3 = rng.uniform(0, 2 * np.pi)
    ph4 = rng.uniform(0, 2 * np.pi)

    # Healthy baseline components (scale naturally with speed^1.5)
    a1 = 0.045 * (s**1.6) * run_gain
    a2 = 0.014 * (s**1.4) * run_gain
    a3 = 0.008 * (s**1.3) * run_gain
    a4 = 0.006 * (s**1.2) * run_gain
    noise_std = 0.022 * (s**1.2) * run_gain

    ax = (
        a1 * np.sin(2 * np.pi * f1 * t + ph1)
        + a2 * np.sin(2 * np.pi * 2 * f1 * t + ph2)
        + a3 * np.sin(2 * np.pi * 3 * f1 * t + ph3)
        + a4 * np.sin(2 * np.pi * 4 * f1 * t + ph4)
        + rng.normal(0.0, noise_std, N_SAMPLES)
    )
    ay = (
        a1 * np.cos(2 * np.pi * f1 * t + ph1)
        + a2 * np.cos(2 * np.pi * 2 * f1 * t + ph2 + 0.2)
        + a3 * np.cos(2 * np.pi * 3 * f1 * t + ph3 - 0.15)
        + a4 * np.cos(2 * np.pi * 4 * f1 * t + ph4 + 0.1)
        + rng.normal(0.0, noise_std, N_SAMPLES)
    )

    # Slight healthy BO-motor plastic gear mesh ripple (~45-90 Hz)
    f_gear = 18.0 * f1
    if f_gear < 110.0:
        gear_amp = 0.012 * (s**1.1) * run_gain
        ax += gear_amp * np.sin(2 * np.pi * f_gear * t + rng.uniform(0, 2 * np.pi))
        ay += gear_amp * np.cos(2 * np.pi * f_gear * t + rng.uniform(0, 2 * np.pi))

    # Healthy BO motor current (Amps) measured via ACS712
    motor_current = (0.18 + 0.09 * s) * rng.normal(1.0, 0.05)

    if condition == "healthy_idle":
        pass

    elif condition == "healthy_load":
        # Normal cutting/friction load: ACS712 current jumps 1.45x - 2.3x, vibration stays calm
        motor_current *= rng.uniform(1.45, 2.30)
        load_bump = rng.uniform(1.05, 1.18)
        ax *= load_bump
        ay *= load_bump

    elif condition == "imbalance":
        # Off-center mass -> pure synchronous 1x wave scaling with speed^2
        amp_imb = (0.095 + 0.145 * severity) * (s**1.9) * rng.uniform(0.85, 1.15)
        ax += amp_imb * np.sin(2 * np.pi * f1 * t + ph1)
        ay += amp_imb * np.cos(2 * np.pi * f1 * t + ph1)
        motor_current *= rng.uniform(1.04, 1.22)

    elif condition == "looseness":
        # Loose motor mount -> strong synchronous 2x, 3x, 4x harmonics
        g = (0.60 + 0.70 * severity) * (s**1.5) * rng.uniform(0.85, 1.15)
        ax += (
            0.030 * g * np.sin(2 * np.pi * f1 * t + ph1)
            + 0.085 * g * np.sin(2 * np.pi * 2 * f1 * t + ph2)
            + 0.068 * g * np.sin(2 * np.pi * 3 * f1 * t + ph3)
            + 0.052 * g * np.sin(2 * np.pi * 4 * f1 * t + ph4)
        )
        ay += (
            0.030 * g * np.cos(2 * np.pi * f1 * t + ph1)
            + 0.085 * g * np.cos(2 * np.pi * 2 * f1 * t + ph2)
            + 0.068 * g * np.cos(2 * np.pi * 3 * f1 * t + ph3)
            + 0.052 * g * np.cos(2 * np.pi * 4 * f1 * t + ph4)
        )
        motor_current *= rng.uniform(1.05, 1.25)

    elif condition == "unseen_anomaly":
        # Out-of-distribution non-synchronous rubbing / sharp impacts (65-95 Hz ringing)
        # Used ONLY to verify Stage 1 Anomaly Gate catches unknown non-sync faults!
        f_imp = 3.57 * f1
        f_ring = rng.uniform(68.0, 96.0)
        decay_tau = rng.uniform(0.008, 0.015)
        imp_amp = 0.28 * (s**1.3) * rng.uniform(0.85, 1.15)

        period = 1.0 / f_imp
        impact_times = np.arange(rng.uniform(0.0, period), N_SAMPLES / FS, period)
        for ti in impact_times:
            dt = t - (ti + rng.normal(0.0, 0.002))
            mask = (dt >= 0.0) & (dt < 0.06)
            env = imp_amp * np.exp(-dt[mask] / decay_tau) * rng.uniform(0.8, 1.25)
            ax[mask] += env * np.sin(2 * np.pi * f_ring * dt[mask])
            ay[mask] += env * np.cos(2 * np.pi * f_ring * dt[mask])
        motor_current *= rng.uniform(1.25, 1.75)

    # Static gravity DC offset (slight MPU-6050 mounting tilt)
    ax += 0.12
    ay -= 0.08
    return ax, ay, float(max(0.02, motor_current))


def simulate_run(
    rng: np.random.Generator,
    run_id: int,
    condition: str,
    label: int,
    base_rpm: float,
    severity: float = 1.0,
    n_windows: int = 30,
) -> pd.DataFrame:
    """Simulate one ~60-second run (30 x 2.048 s windows) with IR tachometer RPM."""
    run_gain = float(rng.normal(1.0, 0.05))
    rows = []
    for _ in range(n_windows):
        true_rpm = float(np.clip(base_rpm + rng.normal(0.0, base_rpm * 0.02), 110.0, 350.0))
        # IR reflective tachometer reading (+/- 2.5 RPM realistic jitter)
        ir_rpm = float(np.clip(true_rpm + rng.normal(0.0, 2.5), 90.0, 380.0))
        ax, ay, curr = synthesize_window_waveform(rng, true_rpm, condition, severity, run_gain)
        rpm_used, feats = extract_features_from_waveform(ax, ay, curr, rpm_hint=ir_rpm)
        row = {
            "run_id": run_id,
            "label": label,
            "condition": condition,
            "severity": severity,
            "true_rpm": round(true_rpm, 2),
            "rpm": round(rpm_used, 2),
        }
        for name, val in zip(FEATURE_NAMES, feats):
            row[name] = float(val)
        rows.append(row)
    return pd.DataFrame(rows)


def generate_all(output_dir: Path, seed: int = 42) -> tuple[pd.DataFrame, pd.DataFrame]:
    rng = np.random.default_rng(seed)
    speeds = [150.0, 220.0, 290.0]  # Low, Mid, High BO-motor speeds

    runs = []
    run_id = 1

    # 12 NORMAL runs (6 idle + 6 under load across all 3 speeds)
    for speed in speeds:
        for _ in range(2):
            runs.append(simulate_run(rng, run_id, "healthy_idle", 0, speed, 0.0))
            run_id += 1
        for _ in range(2):
            runs.append(simulate_run(rng, run_id, "healthy_load", 0, speed, 0.0))
            run_id += 1

    # 12 IMBALANCE runs (6 mild @ 0.5, 6 severe @ 1.0 across all 3 speeds)
    for speed in speeds:
        for sev in [0.5, 0.5, 1.0, 1.0]:
            runs.append(simulate_run(rng, run_id, "imbalance", 1, speed, sev))
            run_id += 1

    # 12 LOOSENESS runs (mild to severe across all 3 speeds)
    for speed in speeds:
        for sev in [0.55, 0.70, 0.85, 1.0]:
            runs.append(simulate_run(rng, run_id, "looseness", 2, speed, sev))
            run_id += 1

    dataset = pd.concat(runs, ignore_index=True)

    # Extra OOD non-synchronous rubbing/impact runs to test Stage 1 CAUSE_UNKNOWN catch
    ood_runs = [
        simulate_run(rng, 100 + i, "unseen_anomaly", -1, spd, 1.0)
        for i, spd in enumerate(speeds)
    ]
    ood_df = pd.concat(ood_runs, ignore_index=True)

    output_dir.mkdir(parents=True, exist_ok=True)
    dataset.to_csv(output_dir / "synthetic_spindle_3class_dataset.csv", index=False)
    try:
        dataset.to_csv(output_dir / "synthetic_spindle_dataset.csv", index=False)
    except PermissionError:
        print("Note: synthetic_spindle_dataset.csv is open in another app; saved to synthetic_spindle_3class_dataset.csv")
    ood_df.to_csv(output_dir / "unseen_anomaly_test.csv", index=False)
    return dataset, ood_df


if __name__ == "__main__":
    out = Path(__file__).parent / "data"
    df, ood = generate_all(out)
    rpm_err = np.mean(np.abs(df["rpm"] - df["true_rpm"]))
    print(f"Generated {len(df)} 3-class DSP windows across {df['run_id'].nunique()} runs.")
    print(f"IR Tachometer RPM MAE: {rpm_err:.2f} RPM")
    print(df.groupby(["label", "condition"])["run_id"].nunique().rename("num_runs"))
