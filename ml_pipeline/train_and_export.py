"""
Spindle Condition Diagnostics - DSP + Edge ML Trainer & ESP32-C3 C++ Exporter
-----------------------------------------------------------------------------
Trains on time-domain DSP-extracted Synchronous + Non-Synchronous features
(no mic pre-amp required!), evaluates strictly on unseen complete runs, and
exports a single self-contained C++ header (`export/spindle_model.h`) containing:
  1. Digital Butterworth Band-Pass Filter Bank (Sync 1.5-38 Hz & Non-Sync HF 40-115 Hz)
  2. Continuous Linear RPM Healthy Baselines + 1-Button Auto-Calibrate API
  3. Stage 1: Weighted Standardized Anomaly Detector + 0-100% Health Score
  4. Stage 2: 30-Tree Random Forest with exact vote agreement (>= 18/30)
  5. 3-of-5 Temporal Voter + Actionable Maintenance Diagnostics
"""

from __future__ import annotations

import argparse
from collections import Counter, deque
from pathlib import Path

import numpy as np
import pandas as pd
from sklearn.ensemble import RandomForestClassifier
from sklearn.metrics import confusion_matrix

from dsp_features import (
    CLASS_MAP,
    FEATURE_NAMES,
    FS,
    HF_HIGH_HZ,
    HF_LOW_HZ,
    N_SAMPLES,
    SOS_HF,
    SOS_SYNC,
    SYNC_HIGH_HZ,
    SYNC_LOW_HZ,
)
from generate_dataset import generate_all

# f0..f8 = vibration (sync + non-sync BPF) carry full anomaly weight (1.0).
# f9 = motor_current carries lower anomaly weight (0.20) so normal cutting load
# raises current without triggering false anomaly alarms!
CURRENT_FEAT_IDX = 9
ANOMALY_WEIGHTS = np.array(
    [1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 0.20], dtype=np.float64
)
VOTE_MIN_AGREEMENT = 18  # >= 18 of 30 trees must agree on a fault


def split_by_run(df: pd.DataFrame, test_frac: float = 0.30, seed: int = 42):
    """Stratified split by complete run_id (zero window leakage)."""
    rng = np.random.default_rng(seed)
    train_runs, test_runs = [], []

    for _, grp in df.groupby("condition"):
        run_ids = np.array(sorted(grp["run_id"].unique()))
        rng.shuffle(run_ids)
        n_test = max(1, int(round(len(run_ids) * test_frac)))
        test_runs.extend(run_ids[:n_test].tolist())
        train_runs.extend(run_ids[n_test:].tolist())

    train_df = df[df["run_id"].isin(train_runs)].reset_index(drop=True)
    test_df = df[df["run_id"].isin(test_runs)].reset_index(drop=True)
    return train_df, test_df


def fit_rpm_baselines(healthy_df: pd.DataFrame, feature_names: list[str]):
    """Fit b_i(RPM) = slope_i * RPM + intercept_i on healthy idle runs."""
    base_df = healthy_df[healthy_df["condition"] == "healthy_idle"]
    if len(base_df) < 10:
        base_df = healthy_df

    rpm = base_df["rpm"].to_numpy(dtype=np.float64)
    slopes = np.zeros(len(feature_names), dtype=np.float64)
    intercepts = np.zeros(len(feature_names), dtype=np.float64)
    floors = np.zeros(len(feature_names), dtype=np.float64)

    for i, col in enumerate(feature_names):
        y = base_df[col].to_numpy(dtype=np.float64)
        if np.std(rpm) > 1e-3:
            m, c = np.polyfit(rpm, y, 1)
        else:
            m, c = 0.0, float(np.mean(y))
        slopes[i] = m
        intercepts[i] = c
        floors[i] = max(1e-4, 0.25 * float(np.min(y)))

    return slopes, intercepts, floors


def normalize_features(
    df: pd.DataFrame,
    feature_names: list[str],
    slopes: np.ndarray,
    intercepts: np.ndarray,
    floors: np.ndarray,
) -> np.ndarray:
    rpm = df["rpm"].to_numpy(dtype=np.float64)[:, None]
    raw = df[feature_names].to_numpy(dtype=np.float64)
    expected = np.maximum(floors[None, :], rpm * slopes[None, :] + intercepts[None, :])
    return raw / expected


def fit_anomaly_detector(X_healthy_norm: np.ndarray, weights: np.ndarray) -> dict:
    mu = np.mean(X_healthy_norm, axis=0)
    sigma = np.maximum(np.std(X_healthy_norm, axis=0), 0.06)

    z = (X_healthy_norm - mu) / sigma
    scores = np.sqrt(np.sum(weights * (z**2), axis=1) / np.sum(weights))

    p99 = float(np.percentile(scores, 99))
    max_score = float(np.max(scores))
    t_warn = round(1.25 * max(p99, 0.95 * max_score), 4)
    t_crit = round(2.10 * t_warn, 4)

    return {
        "mu": mu,
        "sigma": sigma,
        "weights": weights,
        "t_warn": t_warn,
        "t_crit": t_crit,
        "healthy_max": max_score,
    }


def compute_anomaly_scores(X_norm: np.ndarray, anom: dict) -> np.ndarray:
    z = (X_norm - anom["mu"]) / anom["sigma"]
    w = anom["weights"]
    return np.sqrt(np.sum(w * (z**2), axis=1) / np.sum(w))


def rf_predict_with_votes(clf: RandomForestClassifier, X: np.ndarray):
    n_samples = X.shape[0]
    n_classes = len(clf.classes_)
    votes = np.zeros((n_samples, n_classes), dtype=np.int32)
    for est in clf.estimators_:
        preds = est.predict(X).astype(np.int32)
        votes[np.arange(n_samples), preds] += 1
    best_cls = np.argmax(votes, axis=1)
    best_votes = votes[np.arange(n_samples), best_cls]
    return best_cls, best_votes


def two_stage_predict(
    X_norm: np.ndarray,
    anom: dict,
    clf: RandomForestClassifier,
    min_votes: int = VOTE_MIN_AGREEMENT,
):
    scores = compute_anomaly_scores(X_norm, anom)
    rf_cls, rf_votes = rf_predict_with_votes(clf, X_norm)

    out = np.zeros(len(X_norm), dtype=np.int32)
    for i in range(len(X_norm)):
        if scores[i] < anom["t_warn"]:
            out[i] = 0
        else:
            if rf_cls[i] != 0 and rf_votes[i] >= min_votes:
                out[i] = rf_cls[i]
            else:
                out[i] = 3  # CAUSE_UNKNOWN
    return out, scores, rf_cls, rf_votes


def apply_temporal_voting(run_ids: pd.Series, raw_preds: np.ndarray) -> np.ndarray:
    smoothed = np.zeros_like(raw_preds)
    for rid in run_ids.unique():
        idx = np.where(run_ids.to_numpy() == rid)[0]
        buf: deque[int] = deque(maxlen=5)
        current_state = 0
        for j in idx:
            buf.append(int(raw_preds[j]))
            top_state, count = Counter(buf).most_common(1)[0]
            if count >= 3:
                current_state = top_state
            smoothed[j] = current_state
    return smoothed


def fixed_threshold_benchmark(train_df: pd.DataFrame, test_df: pd.DataFrame) -> dict:
    low_healthy = train_df[(train_df["label"] == 0) & (train_df["rpm"] <= 235.0)]
    fixed_rms_limit = float(np.percentile(low_healthy["vib_rms"], 99)) * 1.15

    test_healthy = test_df[test_df["label"] == 0]
    test_high_rpm_healthy = test_healthy[test_healthy["rpm"] >= 260.0]
    test_faults = test_df[test_df["label"] != 0]

    return {
        "fixed_rms_limit": fixed_rms_limit,
        "far_all_healthy": float(np.mean(test_healthy["vib_rms"] >= fixed_rms_limit)),
        "far_high_rpm_healthy": float(
            np.mean(test_high_rpm_healthy["vib_rms"] >= fixed_rms_limit)
        ),
        "fault_recall": float(np.mean(test_faults["vib_rms"] >= fixed_rms_limit)),
    }


def _emit_tree_cpp(tree, indent: str = "        ") -> str:
    t = tree.tree_

    def recurse(node: int, depth: int) -> str:
        pad = indent + ("  " * depth)
        left = t.children_left[node]
        right = t.children_right[node]
        if left == right:
            cls = int(np.argmax(t.value[node][0]))
            return f"{pad}votes[{cls}]++;\n"
        feat = int(t.feature[node])
        thresh = float(t.threshold[node])
        code = f"{pad}if (x[{feat}] <= {thresh:.6f}f) {{\n"
        code += recurse(left, depth + 1)
        code += f"{pad}}} else {{\n"
        code += recurse(right, depth + 1)
        code += f"{pad}}}\n"
        return code

    return recurse(0, 0)


def _fmt_sos(sos: np.ndarray) -> str:
    rows = []
    for sec in sos:
        # [b0, b1, b2, a0(=1), a1, a2]
        rows.append(
            f"    {{ {sec[0]:.8f}f, {sec[1]:.8f}f, {sec[2]:.8f}f, {sec[4]:.8f}f, {sec[5]:.8f}f }}"
        )
    return ",\n".join(rows)


def export_cpp_header(
    out_path: Path,
    feature_names: list[str],
    slopes: np.ndarray,
    intercepts: np.ndarray,
    floors: np.ndarray,
    anom: dict,
    clf: RandomForestClassifier,
):
    n_feat = len(feature_names)
    n_classes = len(clf.classes_)
    n_trees = len(clf.estimators_)

    def fmt_arr(arr: np.ndarray) -> str:
        return ", ".join(f"{float(v):.6f}f" for v in arr)

    trees_cpp = [
        f"        // Tree {idx}\n" + _emit_tree_cpp(est)
        for idx, est in enumerate(clf.estimators_)
    ]

    header = f"""#ifndef SPINDLE_MODEL_H
#define SPINDLE_MODEL_H

// Auto-generated by train_and_export.py for Glyph C3 (ESP32-C3)
// DSP: 2nd-order Butterworth Sync Band-Pass ({SYNC_LOW_HZ}-{SYNC_HIGH_HZ} Hz) +
//      Non-Sync HF Band-Pass ({HF_LOW_HZ}-{HF_HIGH_HZ} Hz) @ {FS:.0f} Hz, N={N_SAMPLES}
// Features ({n_feat}): {", ".join(feature_names)}
// Classes  ({n_classes}): 0=NORMAL, 1=IMBALANCE, 2=LOOSENESS (+ Stage 1 CAUSE_UNKNOWN & OVERHEAT)

#include <math.h>
#include <stdint.h>

namespace SpindleML {{

static constexpr float DSP_FS_HZ       = {FS:.1f}f;
static constexpr int   DSP_N_SAMPLES   = {N_SAMPLES};
static constexpr int   N_FEATURES      = {n_feat};
static constexpr int   N_CLASSES       = {n_classes};
static constexpr int   N_TREES         = {n_trees};
static constexpr int   MIN_VOTES       = {VOTE_MIN_AGREEMENT};
static constexpr int   CURRENT_IDX     = {CURRENT_FEAT_IDX};

// =========================================================================
// STAGE 0: Digital Butterworth Band-Pass Filter Bank (Direct Form II Transposed)
// =========================================================================
struct BiquadCoeff {{
    float b0, b1, b2, a1, a2;
}};

// Synchronous Band-Pass ({SYNC_LOW_HZ:.1f} - {SYNC_HIGH_HZ:.1f} Hz @ {FS:.0f} Hz) -> isolates 1x..4x
static constexpr int SOS_SYNC_STAGES = {len(SOS_SYNC)};
static constexpr BiquadCoeff SOS_SYNC[SOS_SYNC_STAGES] = {{
{_fmt_sos(SOS_SYNC)}
}};

// Non-Synchronous HF Band-Pass ({HF_LOW_HZ:.1f} - {HF_HIGH_HZ:.1f} Hz @ {FS:.0f} Hz) -> isolates bearing impacts
static constexpr int SOS_HF_STAGES = {len(SOS_HF)};
static constexpr BiquadCoeff SOS_HF[SOS_HF_STAGES] = {{
{_fmt_sos(SOS_HF)}
}};

inline void applySOSFilter(const float *in, float *out, int n,
                           const BiquadCoeff *sos, int n_stages) {{
    for (int i = 0; i < n; ++i) out[i] = in[i];
    for (int s = 0; s < n_stages; ++s) {{
        float z1 = 0.0f, z2 = 0.0f;
        const float b0 = sos[s].b0, b1 = sos[s].b1, b2 = sos[s].b2;
        const float a1 = sos[s].a1, a2 = sos[s].a2;
        for (int i = 0; i < n; ++i) {{
            float x = out[i];
            float y = b0 * x + z1;
            z1 = b1 * x - a1 * y + z2;
            z2 = b2 * x - a2 * y;
            out[i] = y;
        }}
    }}
}}

inline void filterSyncBand(const float *in, float *out, int n = DSP_N_SAMPLES) {{
    applySOSFilter(in, out, n, SOS_SYNC, SOS_SYNC_STAGES);
}}

inline void filterNonSyncHFBand(const float *in, float *out, int n = DSP_N_SAMPLES) {{
    applySOSFilter(in, out, n, SOS_HF, SOS_HF_STAGES);
}}

// =========================================================================
// STAGE 1 & 2: Speed Baselines, Anomaly Detector & 30-Tree Random Forest
// =========================================================================
static constexpr float DEFAULT_SLOPE[N_FEATURES]     = {{ {fmt_arr(slopes)} }};
static constexpr float DEFAULT_INTERCEPT[N_FEATURES] = {{ {fmt_arr(intercepts)} }};
static constexpr float BASELINE_FLOOR[N_FEATURES]    = {{ {fmt_arr(floors)} }};

static constexpr float ANOM_MU[N_FEATURES]     = {{ {fmt_arr(anom['mu'])} }};
static constexpr float ANOM_SIGMA[N_FEATURES]  = {{ {fmt_arr(anom['sigma'])} }};
static constexpr float ANOM_WEIGHT[N_FEATURES] = {{ {fmt_arr(anom['weights'])} }};
static constexpr float ANOM_W_SUM              = {float(np.sum(anom['weights'])):.6f}f;
static constexpr float T_WARN                  = {float(anom['t_warn']):.6f}f;
static constexpr float T_CRIT                  = {float(anom['t_crit']):.6f}f;
static constexpr float LOAD_CURRENT_RATIO      = 1.30f;

enum DiagState : uint8_t {{
    STATE_NORMAL        = 0,
    STATE_NORMAL_LOAD   = 1,
    STATE_IMBALANCE     = 2,
    STATE_LOOSENESS     = 3,
    STATE_CAUSE_UNKNOWN = 4,
    STATE_OVERHEAT      = 5
}};

enum Severity : uint8_t {{
    SEV_GREEN  = 0,
    SEV_YELLOW = 1,
    SEV_RED    = 2
}};

struct DiagResult {{
    DiagState state;
    Severity  severity;
    float     anomaly_score;
    uint8_t   health_pct;
    uint8_t   rf_class;
    uint8_t   tree_votes;
    const char* label;
    const char* action;
}};

inline const char* stateLabel(DiagState s) {{
    switch (s) {{
        case STATE_NORMAL:        return "NORMAL";
        case STATE_NORMAL_LOAD:   return "NORMAL (LOAD)";
        case STATE_IMBALANCE:     return "IMBALANCE";
        case STATE_LOOSENESS:     return "LOOSENESS";
        case STATE_CAUSE_UNKNOWN: return "CAUSE UNKNOWN";
        case STATE_OVERHEAT:      return "OVERHEAT!";
        default:                  return "UNKNOWN";
    }}
}}

inline const char* stateAction(DiagState s) {{
    switch (s) {{
        case STATE_NORMAL:        return "CONTINUE: Healthy";
        case STATE_NORMAL_LOAD:   return "CONTINUE: Load OK";
        case STATE_IMBALANCE:     return "Check rotor/mass";
        case STATE_LOOSENESS:     return "Tighten mount bolts";
        case STATE_CAUSE_UNKNOWN: return "Non-sync anomaly!";
        case STATE_OVERHEAT:      return "STOP: Cool motor";
        default:                  return "Inspect spindle";
    }}
}}

inline int predictRF(const float x[N_FEATURES], int &max_votes_out) {{
    int votes[N_CLASSES] = {{0}};
{"".join(trees_cpp)}
    int best_cls = 0;
    int best_votes = votes[0];
    for (int c = 1; c < N_CLASSES; ++c) {{
        if (votes[c] > best_votes) {{
            best_votes = votes[c];
            best_cls = c;
        }}
    }}
    max_votes_out = best_votes;
    return best_cls;
}}

inline float computeAnomalyScore(const float x[N_FEATURES]) {{
    float acc = 0.0f;
    for (int i = 0; i < N_FEATURES; ++i) {{
        float z = (x[i] - ANOM_MU[i]) / ANOM_SIGMA[i];
        acc += ANOM_WEIGHT[i] * z * z;
    }}
    return sqrtf(acc / ANOM_W_SUM);
}}

inline uint8_t computeHealthPercent(float anomaly_score) {{
    float excess = anomaly_score - (0.5f * T_WARN);
    if (excess <= 0.0f) return 100;
    float pct = 100.0f * (1.0f - excess / (2.5f * T_WARN));
    if (pct < 0.0f) pct = 0.0f;
    if (pct > 100.0f) pct = 100.0f;
    return (uint8_t)(pct + 0.5f);
}}

class SpindleEngine {{
public:
    float slope[N_FEATURES];
    float intercept[N_FEATURES];
    float floor_val[N_FEATURES];
    float temp_limit_c = 60.0f;

    SpindleEngine() {{
        resetDefaultBaseline();
        resetVoter();
    }}

    void resetDefaultBaseline() {{
        for (int i = 0; i < N_FEATURES; ++i) {{
            slope[i] = DEFAULT_SLOPE[i];
            intercept[i] = DEFAULT_INTERCEPT[i];
            floor_val[i] = BASELINE_FLOOR[i];
        }}
    }}

    void setSingleSpeedBaseline(const float healthy_mean_raw[N_FEATURES]) {{
        for (int i = 0; i < N_FEATURES; ++i) {{
            slope[i] = 0.0f;
            intercept[i] = (healthy_mean_raw[i] > 1e-4f) ? healthy_mean_raw[i] : 1e-4f;
            floor_val[i] = 1e-4f;
        }}
    }}

    void setTwoSpeedBaseline(float rpm_low, const float raw_low[N_FEATURES],
                             float rpm_high, const float raw_high[N_FEATURES]) {{
        float drpm = rpm_high - rpm_low;
        if (fabsf(drpm) < 15.0f) {{
            setSingleSpeedBaseline(raw_low);
            return;
        }}
        for (int i = 0; i < N_FEATURES; ++i) {{
            slope[i] = (raw_high[i] - raw_low[i]) / drpm;
            intercept[i] = raw_low[i] - slope[i] * rpm_low;
            float min_val = (raw_low[i] < raw_high[i]) ? raw_low[i] : raw_high[i];
            floor_val[i] = (min_val * 0.25f > 1e-4f) ? (min_val * 0.25f) : 1e-4f;
        }}
    }}

    void resetVoter() {{
        hist_count_ = 0;
        hist_idx_ = 0;
        voted_state_ = STATE_NORMAL;
    }}

    void normalize(float rpm, const float raw[N_FEATURES], float norm_out[N_FEATURES]) const {{
        for (int i = 0; i < N_FEATURES; ++i) {{
            float expected = slope[i] * rpm + intercept[i];
            if (expected < floor_val[i]) expected = floor_val[i];
            norm_out[i] = raw[i] / expected;
        }}
    }}

    DiagResult diagnoseNormalized(const float norm[N_FEATURES], float temp_c = 28.0f, bool use_voter = true) {{
        float score = computeAnomalyScore(norm);
        int votes = 0;
        int rf_cls = predictRF(norm, votes);

        DiagState raw_state = STATE_NORMAL;
        if (temp_c >= temp_limit_c) {{
            raw_state = STATE_OVERHEAT;
        }} else if (score < T_WARN) {{
            raw_state = (norm[CURRENT_IDX] >= LOAD_CURRENT_RATIO) ? STATE_NORMAL_LOAD : STATE_NORMAL;
        }} else {{
            if (rf_cls != 0 && votes >= MIN_VOTES) {{
                raw_state = (rf_cls == 1) ? STATE_IMBALANCE : STATE_LOOSENESS;
            }} else {{
                raw_state = STATE_CAUSE_UNKNOWN;
            }}
        }}

        DiagState final_state = raw_state;
        if (use_voter && raw_state != STATE_OVERHEAT) {{
            final_state = updateVoter(raw_state);
        }}

        Severity sev = SEV_GREEN;
        if (final_state == STATE_OVERHEAT) {{
            sev = SEV_RED;
        }} else if (final_state == STATE_NORMAL || final_state == STATE_NORMAL_LOAD) {{
            sev = SEV_GREEN;
        }} else if (final_state == STATE_CAUSE_UNKNOWN) {{
            sev = SEV_YELLOW;
        }} else {{
            sev = (score >= T_CRIT) ? SEV_RED : SEV_YELLOW;
        }}

        DiagResult res;
        res.state = final_state;
        res.severity = sev;
        res.anomaly_score = score;
        res.health_pct = computeHealthPercent(score);
        res.rf_class = (uint8_t)rf_cls;
        res.tree_votes = (uint8_t)votes;
        res.label = stateLabel(final_state);
        res.action = stateAction(final_state);
        return res;
    }}

    DiagResult diagnoseRaw(float rpm, const float raw[N_FEATURES], float temp_c = 28.0f, bool use_voter = true) {{
        float norm[N_FEATURES];
        normalize(rpm, raw, norm);
        return diagnoseNormalized(norm, temp_c, use_voter);
    }}

private:
    DiagState hist_[5];
    uint8_t   hist_count_;
    uint8_t   hist_idx_;
    DiagState voted_state_;

    DiagState updateVoter(DiagState s) {{
        hist_[hist_idx_] = s;
        hist_idx_ = (hist_idx_ + 1) % 5;
        if (hist_count_ < 5) hist_count_++;

        for (uint8_t i = 0; i < hist_count_; ++i) {{
            uint8_t cnt = 0;
            for (uint8_t j = 0; j < hist_count_; ++j) {{
                if (hist_[j] == hist_[i]) cnt++;
            }}
            if (cnt >= 3) {{
                voted_state_ = hist_[i];
                break;
            }}
        }}
        return voted_state_;
    }}
}};

}}  // namespace SpindleML

#endif  // SPINDLE_MODEL_H
"""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(header, encoding="utf-8")


def export_cpp_parity_test(
    out_path: Path,
    X_test_norm: np.ndarray,
    rf_cls: np.ndarray,
    rf_votes: np.ndarray,
    scores: np.ndarray,
    n_samples: int = 25,
):
    rng = np.random.default_rng(123)
    idx = rng.choice(len(X_test_norm), size=min(n_samples, len(X_test_norm)), replace=False)

    lines = [
        '#include <iostream>',
        '#include <cmath>',
        '#include "spindle_model.h"',
        '',
        'int main() {',
        '    int mismatches = 0;',
    ]
    for k, i in enumerate(idx):
        vec = ", ".join(f"{float(v):.6f}f" for v in X_test_norm[i])
        lines.extend([
            "    {",
            f"        float x[{X_test_norm.shape[1]}] = {{ {vec} }};",
            "        int votes = 0;",
            "        int cls = SpindleML::predictRF(x, votes);",
            "        float score = SpindleML::computeAnomalyScore(x);",
            f"        if (cls != {int(rf_cls[i])} || votes != {int(rf_votes[i])} || fabsf(score - {float(scores[i]):.5f}f) > 1e-3f) {{",
            f'            std::cerr << "Mismatch at test {k}\\n";',
            "            mismatches++;",
            "        }",
            "    }",
        ])

    lines.extend([
        '    if (mismatches == 0) {',
        f'        std::cout << "PASS: All {len(idx)} C++ predictions match Python 100%!" << std::endl;',
        '        return 0;',
        '    }',
        '    return 1;',
        '}',
    ])
    out_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description="Train DSP + Edge ML Spindle Model")
    parser.add_argument("--csv", type=Path, default=None, help="Optional real logged CSV")
    args = parser.parse_args()

    base_dir = Path(__file__).parent
    data_dir = base_dir / "data"
    export_dir = base_dir / "export"
    results_dir = base_dir / "results"
    results_dir.mkdir(parents=True, exist_ok=True)

    if args.csv is not None and args.csv.exists():
        df = pd.read_csv(args.csv)
        _, ood_df = generate_all(data_dir)
    else:
        df, ood_df = generate_all(data_dir)

    train_df, test_df = split_by_run(df, test_frac=0.30, seed=42)
    fixed = fixed_threshold_benchmark(train_df, test_df)

    slopes, intercepts, floors = fit_rpm_baselines(
        train_df[train_df["label"] == 0], FEATURE_NAMES
    )
    X_train = normalize_features(train_df, FEATURE_NAMES, slopes, intercepts, floors)
    y_train = train_df["label"].to_numpy(dtype=np.int32)
    X_test = normalize_features(test_df, FEATURE_NAMES, slopes, intercepts, floors)
    y_test = test_df["label"].to_numpy(dtype=np.int32)
    X_ood = normalize_features(ood_df, FEATURE_NAMES, slopes, intercepts, floors)

    anom = fit_anomaly_detector(X_train[y_train == 0], ANOMALY_WEIGHTS)
    clf = RandomForestClassifier(
        n_estimators=30,
        max_depth=5,
        min_samples_leaf=5,
        class_weight="balanced",
        random_state=42,
    )
    clf.fit(X_train, y_train)

    raw_preds, test_scores, rf_cls, rf_votes = two_stage_predict(X_test, anom, clf)
    smooth_preds = apply_temporal_voting(test_df["run_id"], raw_preds)

    steady_mask = np.ones(len(test_df), dtype=bool)
    for rid in test_df["run_id"].unique():
        idx = np.where(test_df["run_id"].to_numpy() == rid)[0]
        steady_mask[idx[:2]] = False

    cm_raw = confusion_matrix(y_test, raw_preds, labels=[0, 1, 2, 3])
    healthy_mask = y_test == 0
    healthy_idle_mask = test_df["condition"].to_numpy() == "healthy_idle"
    healthy_load_mask = test_df["condition"].to_numpy() == "healthy_load"

    ood_preds, ood_scores, _, _ = two_stage_predict(X_ood, anom, clf)

    export_path = export_dir / "spindle_model.h"
    export_cpp_header(export_path, FEATURE_NAMES, slopes, intercepts, floors, anom, clf)
    export_cpp_parity_test(export_dir / "verify_model.cpp", X_test, rf_cls, rf_votes, test_scores)

    rpm_mae = float(np.mean(np.abs(df["rpm"] - df["true_rpm"]))) if "true_rpm" in df else 0.0

    lines = [
        "================ DSP + SYNC/NON-SYNC SEGREGATION SUMMARY (3-CLASS) ================",
        f"Time-Domain Waveform Simulation -> 250 Hz, 512 samples/window (0.488 Hz bins)",
        f"Filter Bank: Sync BPF ({SYNC_LOW_HZ}-{SYNC_HIGH_HZ} Hz) + Non-Sync HF BPF ({HF_LOW_HZ}-{HF_HIGH_HZ} Hz)",
        f"IR Tachometer RPM Estimation MAE: {rpm_mae:.2f} RPM",
        "",
        "================ BASELINE: CONVENTIONAL FIXED RMS THRESHOLD ================",
        f"Fixed RMS threshold (calibrated at <=235 RPM): {fixed['fixed_rms_limit']:.4f}",
        f"  False Alarm Rate (all healthy speeds/loads): {fixed['far_all_healthy'] * 100:5.1f}%",
        f"  False Alarm Rate (high-RPM healthy >=260)  : {fixed['far_high_rpm_healthy'] * 100:5.1f}%",
        f"  Fault Detection Recall                     : {fixed['fault_recall'] * 100:5.1f}%",
        "",
        "================ OUR DSP + 2-STAGE EDGE ML MODEL (3-CLASS + ACS712 LOAD) ================",
        f"Train runs: {train_df['run_id'].nunique()} ({len(train_df)} windows) | "
        f"Unseen Test runs: {test_df['run_id'].nunique()} ({len(test_df)} windows)",
        f"Anomaly Thresholds: T_warn = {anom['t_warn']:.3f}, T_crit = {anom['t_crit']:.3f} "
        f"(Healthy train max = {anom['healthy_max']:.3f})",
        "",
        "False Alarm Rate (on unseen healthy runs):",
        f"  Single-window FAR          : {np.mean(raw_preds[healthy_mask] != 0) * 100:5.2f}%",
        f"  3-of-5 Smoothed FAR (all)  : {np.mean(smooth_preds[healthy_mask] != 0) * 100:5.2f}%",
        f"    -> Healthy Idle FAR      : {np.mean(smooth_preds[healthy_idle_mask] != 0) * 100:5.2f}%",
        f"    -> Healthy Under-Load FAR: {np.mean(smooth_preds[healthy_load_mask] != 0) * 100:5.2f}%",
        "",
        "Per-Fault Recall on unseen runs (Single-window vs. 3-of-5 steady-state):",
    ]
    for cls_id in [1, 2]:
        m_all = y_test == cls_id
        m_ss = m_all & steady_mask
        r_single = float(np.mean(raw_preds[m_all] == cls_id))
        r_exact = float(np.mean(smooth_preds[m_ss] == cls_id))
        r_any = float(np.mean(smooth_preds[m_ss] != 0))
        lines.append(
            f"  {CLASS_MAP[cls_id]:<16s}: Single-win = {r_single * 100:5.1f}% | "
            f"3-of-5 Exact = {r_exact * 100:5.1f}% | Any-fault = {r_any * 100:5.1f}%"
        )

    lines.extend([
        "",
        f"OOD Unseen Non-Sync Rubbing/Impact Anomaly ({len(ood_df)} windows):",
        f"  Flagged as Abnormal: {np.mean(ood_preds != 0) * 100:5.1f}% "
        f"(CAUSE_UNKNOWN: {np.mean(ood_preds == 3) * 100:5.1f}%, mean D={np.mean(ood_scores):.2f})",
        "",
        "Confusion Matrix (Single-window; rows=True [0..2], cols=Pred [0=NORM, 1=IMB, 2=LOOSE, 3=UNK]):",
    ])
    for r_idx in range(3):
        row_str = "  ".join(f"{cm_raw[r_idx, c]:4d}" for c in range(4))
        lines.append(f"  True {CLASS_MAP[r_idx]:<14s}: [ {row_str} ]")

    imp_order = np.argsort(clf.feature_importances_)[::-1]
    lines.append("\nTop Feature Importances (Random Forest):")
    for idx in imp_order[:7]:
        lines.append(f"  {FEATURE_NAMES[idx]:<16s}: {clf.feature_importances_[idx]:.3f}")

    lines.append(f"\nExported DSP + ML C++ header: {export_path} ({export_path.stat().st_size / 1024:.1f} KB source)\n")
    report = "\n".join(lines)
    print(report)
    (results_dir / "evaluation_report.txt").write_text(report, encoding="utf-8")


if __name__ == "__main__":
    main()
