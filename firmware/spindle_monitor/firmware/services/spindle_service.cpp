/** @file spindle_service.cpp
 * Sequential acquisition, 3-class DSP+ML, calibration, HMI, and 't' bare-board Self-Test.
 * Aligned to Team_20.zip PCB (Glyph C3 / ESP32-C3).
 */
#include "spindle_service.h"
#include "spindle_io.h"
#include "spindle_dsp.h"
#include "app_config.h"
#include "pins.h"
#include "osal.h"
#include "../../../sources/spindle_model.h"
#include <cmath>
#include <cstdio>
#include <cstring>

namespace {
constexpr float kPi = 3.14159265358979323846f;
static SpindleML::SpindleEngine engine;
static float x[APP_SAMPLE_COUNT], y[APP_SAMPLE_COUNT];
static float calibration_sum[10];
static uint8_t duty;
static bool sweep, csv, calibrating, interlock = false;
static unsigned calibration_count, sweep_windows, sweep_index, speed_idx;
static float calibration_rpm, calibration_rpm_sum;
static bool green, red;
static int64_t alarm_until;
static uint32_t dropped_messages;
static const uint8_t speeds[] = {APP_PWM_LOW, APP_PWM_MID, APP_PWM_HIGH};
static const char *const speed_names[] = {"LOW", "MID", "HIGH"};

static bool btn_down;
static int64_t btn_down_at;
static bool btn_long_fired;

static void emit(const char *message)
{
    if (!spindle_io_write(message)) { ++dropped_messages; }
}

static void set_motor(uint8_t requested)
{
    if (!spindle_io_motor(requested)) {
        interlock = true;
        requested = 0;
        if (!spindle_io_motor(0)) { emit("# FATAL motor stop output failed\n"); }
    }
    duty = requested;
}

static void cancel_calibration(void)
{
    calibrating = false;
    calibration_count = 0;
    calibration_rpm_sum = 0.0f;
    memset(calibration_sum, 0, sizeof(calibration_sum));
}

static bool poll_button(bool can_run)
{
    const bool pressed = spindle_io_button();
    const int64_t now = spindle_io_now_us();

    if (pressed && !btn_down) {
        btn_down = true;
        btn_down_at = now;
        btn_long_fired = false;
        return false;
    }
    if (pressed && btn_down) {
        if (!btn_long_fired && (now - btn_down_at >= 1800000LL)) {
            btn_long_fired = true;
            if (can_run && duty != 0) {
                cancel_calibration();
                calibrating = true;
                sweep = false;
                alarm_until = now + 120000LL;
                (void)spindle_io_outputs(true, true, true);
                emit("# BTN: long press -> calibrating healthy baseline (~6s)...\n");
                return true;
            }
        }
        return false;
    }
    if (!pressed && btn_down) {
        btn_down = false;
        if (!btn_long_fired && (now - btn_down_at >= 40000LL) && can_run) {
            if (duty == 0) {
                speed_idx = 0;
            } else {
                speed_idx = (speed_idx + 1U) % 3U;
            }
            sweep = false;
            cancel_calibration();
            interlock = false;
            set_motor(speeds[speed_idx]);
            engine.resetVoter();
            alarm_until = now + 45000LL;
            (void)spindle_io_outputs(green, red, true);
            char msg[72];
            snprintf(msg, sizeof(msg), "# BTN: speed -> %s (PWM=%u)\n", speed_names[speed_idx], duty);
            emit(msg);
            return true;
        }
    }
    return false;
}

/* ============================================================================
 * ON-CHIP SELF-TEST MODE ('t' — runs on bare Glyph C3 with NO sensors wired!)
 * Synthesizes 5 verified 250 Hz waveforms in RAM -> runs REAL ESP-DSP FFT,
 * Butterworth BPF, 10-feature extractor, and 3-class spindle_model.h engine.
 * ============================================================================ */
static void run_self_test(void)
{
    emit("\n================ ON-CHIP DSP + ML SELF-TEST (TEAM_20 GLYPH C3) ================\n");
    SpindleML::SpindleEngine test_eng; /* Uses compiled defaults; never touches NVS! */
    constexpr float rpm = 220.0f;
    constexpr float f1 = rpm / 60.0f;
    constexpr float fs = 250.0f;
    const uint32_t sim_pulses = 8U;
    /* Exact microsecond span for 7 revolutions @ 220.0 RPM = 1,909,091 us */
    const int64_t sim_span_us = static_cast<int64_t>(llround((7.0 * 60000000.0) / static_cast<double>(rpm)));

    struct Case {
        const char *name;
        SpindleML::DiagState expected;
        float curr_a;
        int mode;
    };
    const Case cases[5] = {
        { "NORMAL (220 RPM)",    SpindleML::STATE_NORMAL,        0.27f, 0 },
        { "NORMAL (UNDER LOAD)", SpindleML::STATE_NORMAL_LOAD,   0.55f, 1 },
        { "IMBALANCE (1x)",      SpindleML::STATE_IMBALANCE,     0.30f, 2 },
        { "LOOSENESS (2x-4x)",   SpindleML::STATE_LOOSENESS,     0.30f, 3 },
        { "NON-SYNC IMPACT/RUB", SpindleML::STATE_CAUSE_UNKNOWN, 0.40f, 4 },
    };

    int passed = 0;
    for (int c = 0; c < 5; ++c) {
        uint32_t lcg = 1234567U + static_cast<uint32_t>(c) * 99991U;
        auto next_gauss = [&]() -> float {
            float s = 0.0f;
            for (int k = 0; k < 3; ++k) {
                lcg = lcg * 1664525U + 1013904223U;
                s += (static_cast<float>(lcg >> 16) / 32768.0f - 1.0f);
            }
            return s * 0.022f;
        };

        for (unsigned i = 0; i < APP_SAMPLE_COUNT; ++i) {
            const float t = static_cast<float>(i) / fs;
            const float n1 = next_gauss(), n2 = next_gauss();
            float a1 = 0.045f, a2 = 0.014f, a3 = 0.008f, a4 = 0.006f;
            if (cases[c].mode == 2) { a1 += 0.24f; }
            if (cases[c].mode == 3) { a1 += 0.03f; a2 += 0.11f; a3 += 0.09f; a4 += 0.07f; }

            const float w1 = 2.0f * kPi * f1 * t;
            const float wg = 2.0f * kPi * (18.0f * f1) * t;
            float sx = a1 * sinf(w1) + a2 * sinf(2.0f * w1) + a3 * sinf(3.0f * w1) + a4 * sinf(4.0f * w1)
                       + 0.012f * sinf(wg) + n1;
            float sy = a1 * cosf(w1) + a2 * cosf(2.0f * w1) + a3 * cosf(3.0f * w1) + a4 * cosf(4.0f * w1)
                       + 0.012f * cosf(wg) + n2;

            if (cases[c].mode == 4) {
                const float dt = fmodf(t, 1.0f / (3.57f * f1));
                if (dt < 0.05f) {
                    const float env = 0.30f * expf(-dt / 0.010f);
                    const float wr = 2.0f * kPi * 80.0f * dt;
                    sx += env * sinf(wr);
                    sy += env * cosf(wr);
                }
            }
            x[i] = sx + 0.12f;
            y[i] = sy - 0.08f;
        }

        float rpm_est = 0.0f, feat[10] = {};
        const int64_t t_dsp0 = spindle_io_now_us();
        const bool ok_dsp = spindle_dsp_extract(x, y, sim_pulses, sim_span_us, &rpm_est, feat);
        feat[9] = cases[c].curr_a; /* Inject simulated load current for self-test */
        const int64_t dsp_us = spindle_io_now_us() - t_dsp0;

        const int64_t t_ml0 = spindle_io_now_us();
        const SpindleML::DiagResult res = test_eng.diagnoseRaw(rpm_est, feat, 28.0f, false);
        const int64_t ml_us = spindle_io_now_us() - t_ml0;

        const bool pass = ok_dsp && (res.state == cases[c].expected);
        if (pass) { ++passed; }

        char line[192];
        snprintf(line, sizeof(line),
            "  [%s] %-20s | D=%5.2f | HP=%3u%% | %-13s (%2u/30) | DSP=%lldus ML=%lldus\n",
            pass ? "PASS" : "FAIL", cases[c].name, static_cast<double>(res.anomaly_score),
            res.health_pct, res.label, res.tree_votes,
            static_cast<long long>(dsp_us), static_cast<long long>(ml_us));
        emit(line);

        /* Exercise physical LEDs, piezo (2.7 kHz Timer 1), and OLED if attached */
        const bool g = res.severity != SpindleML::SEV_RED;
        const bool r = res.severity != SpindleML::SEV_GREEN;
        (void)spindle_io_outputs(g, r, res.severity == SpindleML::SEV_RED);
        char rows[5][32] = {};
        snprintf(rows[0], sizeof(rows[0]), "SELF-TEST %d/5 %s", c + 1, pass ? "OK" : "ERR");
        snprintf(rows[1], sizeof(rows[1]), "RPM:%.0f D:%.2f", static_cast<double>(rpm_est), static_cast<double>(res.anomaly_score));
        snprintf(rows[2], sizeof(rows[2]), "%s", res.label);
        snprintf(rows[3], sizeof(rows[3]), "%s", res.action);
        snprintf(rows[4], sizeof(rows[4]), "HP:%u%% RF:%u/30", res.health_pct, res.tree_votes);
        (void)spindle_io_display(rows);
        osal_delay_ms(220);
        (void)spindle_io_outputs(g, r, false);
        osal_delay_ms(280);
    }

    char summary[96];
    snprintf(summary, sizeof(summary),
             "================ SELF-TEST RESULT: %d / 5 PASSED ================\n\n", passed);
    emit(summary);
    (void)spindle_io_outputs(false, false, false);
}

static void run_i2c_diag(void)
{
    emit("\n=== I2C vs MOTOR ISOLATION DIAGNOSTIC ===\n");
    auto test_step = [](const char *label, uint8_t d) {
        (void)spindle_io_motor(d);
        osal_delay_ms(200);
        int ok = 0;
        float lx = 0.0f, ly = 0.0f;
        for (int i = 0; i < 20; ++i) {
            if (spindle_io_accel(&lx, &ly)) { ++ok; }
            osal_delay_ms(5);
        }
        char buf[128];
        snprintf(buf, sizeof(buf), "  %-22s -> accel OK: %2d/20  (X=%.2f Y=%.2f)\n",
                 label, ok, static_cast<double>(lx), static_cast<double>(ly));
        emit(buf);
    };
    test_step("1. Motor OFF (PWM=0)", 0);
    test_step("2. Motor LOW (PWM=140)", 140);
    test_step("3. Motor MID (PWM=195)", 195);
    test_step("4. Motor FULL DC (255)", 255);
    test_step("5. Motor OFF again", 0);
    emit("=== END DIAGNOSTIC ===\n");
}

static bool controls(bool can_run, bool sampling = false)
{
    static int pending[64];
    static unsigned queued;
    if (poll_button(can_run)) { return true; }

    if (sampling) {
        bool stop = false;
        for (unsigned budget = 0; budget < 16; ++budget) {
            const int command = spindle_io_command();
            if (command < 0) { break; }
            if (command == '0') { stop = true; queued = 0; }
            else if (!stop && queued < 64) { pending[queued++] = command; }
        }
        if (stop) { sweep = false; cancel_calibration(); set_motor(0); }
        return stop;
    }

    bool abort_window = false;
    bool start_calibration = false;

    for (unsigned budget = 0; budget < 16; ++budget) {
        int command = -1;
        if (queued != 0) {
            command = pending[0];
            --queued;
            memmove(pending, pending + 1, queued * sizeof(pending[0]));
        } else {
            command = spindle_io_command();
        }
        if (command < 0) { break; }

        if (command >= '0' && command <= '3') {
            sweep = false;
            cancel_calibration();
            if (command == '0') {
                set_motor(0);
                abort_window = true;
            } else if (can_run) {
                interlock = false;
                speed_idx = static_cast<unsigned>(command - '1');
                set_motor(speeds[speed_idx]);
                engine.resetVoter();
                abort_window = true;
            } else {
                emit("# Motor start blocked: OVERHEAT\n");
            }
        } else if (command == 'w') {
            sweep = !sweep;
            cancel_calibration();
            sweep_windows = 0;
            sweep_index = 0;
            if (sweep && can_run) { interlock = false; speed_idx = 0; set_motor(speeds[0]); abort_window = true; }
        } else if (command == 'c') {
            start_calibration = true;
        } else if (command == 'r') {
            cancel_calibration();
            float baseline[10] = {};
            if (spindle_io_baseline(2, baseline)) {
                engine.resetDefaultBaseline();
                engine.resetVoter();
                emit("# CAL defaults restored\n");
            } else {
                emit("# CAL reset persistence failed; baseline unchanged\n");
            }
        } else if (command == 'l') {
            csv = !csv;
            if (csv) { emit("# CSV: label,run_id,source,load,rpm,f0..f9\n"); }
        } else if (command == 't') {
            sweep = false;
            cancel_calibration();
            set_motor(0);
            run_self_test();
            abort_window = true;
        } else if (command == 'd') {
            sweep = false;
            cancel_calibration();
            set_motor(0);
            run_i2c_diag();
            abort_window = true;
        }
    }

    if (start_calibration && can_run && duty != 0 && !calibrating) {
        cancel_calibration();
        calibrating = true;
        sweep = false;
        emit("# CAL started: collecting 3 healthy windows (~6s)...\n");
        abort_window = true;
    } else if (start_calibration && duty == 0) {
        emit("# CAL ignored: start motor first (press button or send 1/2/3)\n");
    }
    return abort_window;
}

static void alarm_tick(void)
{
    if (alarm_until != 0 && spindle_io_now_us() >= alarm_until) {
        alarm_until = 0;
        (void)spindle_io_outputs(green, red, false);
    }
}

static void render(const SpindleML::DiagResult *result, float rpm, float temperature,
                   const float *features, const char *fault, int64_t dsp_us, int64_t inference_us)
{
    char rows[5][32] = {};
    if (result != nullptr && fault == nullptr) {
        snprintf(rows[0], sizeof(rows[0]), "SPINDLE AI HP:%u%%", result->health_pct);
        snprintf(rows[1], sizeof(rows[1]), "RPM:%.0f  T:%.1fC",
                 static_cast<double>(rpm), static_cast<double>(temperature));
        snprintf(rows[2], sizeof(rows[2]), "%s", calibrating ? "CALIBRATING..." : result->label);
        if (calibrating) {
            snprintf(rows[3], sizeof(rows[3]), "SPD:%s  %u/%u", speed_names[speed_idx], calibration_count, APP_CAL_WINDOWS);
        } else if (result->state == SpindleML::STATE_NORMAL || result->state == SpindleML::STATE_NORMAL_LOAD) {
            snprintf(rows[3], sizeof(rows[3]), "SPD:%-4s CONTINUE", speed_names[speed_idx]);
        } else {
            snprintf(rows[3], sizeof(rows[3]), "%s", result->action);
        }
        snprintf(rows[4], sizeof(rows[4]), "D:%.2f  RF:%u/30", static_cast<double>(result->anomaly_score), result->tree_votes);
        green = result->severity != SpindleML::SEV_RED;
        red = result->severity != SpindleML::SEV_GREEN;
        if (result->severity == SpindleML::SEV_RED) {
            alarm_until = spindle_io_now_us() + static_cast<int64_t>(APP_ALARM_PULSE_MS) * 1000;
        }
    } else {
        snprintf(rows[0], sizeof(rows[0]), "SPINDLE AI READY");
        snprintf(rows[1], sizeof(rows[1]), "T:%.1fC  PRESS BTN", static_cast<double>(temperature));
        snprintf(rows[2], sizeof(rows[2]), "%s", fault == nullptr ? "STOPPED" : fault);
        snprintf(rows[3], sizeof(rows[3]), "RX BTN: SPEED UP");
        green = (fault == nullptr);
        red = (fault != nullptr);
    }
    (void)spindle_io_outputs(green, red, alarm_until != 0);
    (void)spindle_io_display(rows);

    char line[512];
    if (csv && features != nullptr) {
        const int written = snprintf(line, sizeof(line),
            "-1,0,live,0.0,%.2f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n",
            static_cast<double>(rpm), static_cast<double>(features[0]), static_cast<double>(features[1]),
            static_cast<double>(features[2]), static_cast<double>(features[3]), static_cast<double>(features[4]),
            static_cast<double>(features[5]), static_cast<double>(features[6]), static_cast<double>(features[7]),
            static_cast<double>(features[8]), static_cast<double>(features[9]));
        if (written > 0 && static_cast<size_t>(written) < sizeof(line)) { emit(line); }
    } else {
        snprintf(line, sizeof(line),
            "# RPM=%.1f T=%.1fC SPD=%s(%u) %s D=%.2f HP=%u%% RF=%u/30 DSP=%lldus ML=%lldus\n",
            static_cast<double>(rpm), static_cast<double>(temperature), speed_names[speed_idx], duty,
            fault != nullptr ? fault : (result != nullptr ? result->label : "STOPPED"),
            result != nullptr ? static_cast<double>(result->anomaly_score) : 0.0,
            result != nullptr ? result->health_pct : 0U, result != nullptr ? result->tree_votes : 0U,
            static_cast<long long>(dsp_us), static_cast<long long>(inference_us));
        emit(line);
    }
}
}

void spindle_service_run(void)
{
    if (!spindle_io_init()) { return; }
    emit("\n# TEAM_20 GLYPH C3 SPINDLE AI (Demo Mode); RX BTN=speed/cal, cmds: 0/1/2/3/w/c/r/l/t\n");

    float baseline[10];
    const bool has_saved_baseline = spindle_io_baseline(0, baseline);
    if (has_saved_baseline) {
        engine.setSingleSpeedBaseline(baseline, 200.0f);
        emit("# NVS: loaded calibrated healthy baseline\n");
    }

    float raw_temp = NAN;
    int64_t temp_at = 0;
    (void)spindle_io_temperature(&raw_temp, &temp_at);
    (void)spindle_io_mpu_init();
    osal_delay_ms(150);

    /* Demo Auto-Start at Speed 1 (LOW); auto-calibrates on first boot if no NVS baseline saved */
    speed_idx = 0;
    interlock = false;
    set_motor(speeds[speed_idx]);
    if (!has_saved_baseline) {
        cancel_calibration();
        calibrating = true;
        emit("# Auto-calibrating healthy baseline (3 windows ~6s)...\n");
    }

    int64_t last_idle_print = 0;

    for (;;) {
        (void)spindle_io_temperature(&raw_temp, &temp_at);
        const bool temp_live = temp_at != 0 && std::isfinite(raw_temp) &&
                               (spindle_io_now_us() - temp_at <= APP_TEMP_STALE_US);
        const float eff_temp = temp_live ? raw_temp : APP_TEMP_FALLBACK_C;
        const bool overheat = temp_live && eff_temp >= 60.0f;
        const bool can_run = !overheat;

        if (overheat) {
            interlock = true;
            set_motor(0);
            cancel_calibration();
        }
        (void)controls(can_run);
        alarm_tick();

        if (!can_run || interlock || duty == 0) {
            const char *fault = overheat ? "OVERHEAT!" : nullptr;
            const int64_t now = spindle_io_now_us();
            if (now - last_idle_print >= 1500000LL) {
                last_idle_print = now;
                render(nullptr, 0.0f, eff_temp, nullptr, fault, 0, 0);
            }
            osal_delay_ms(30);
            continue;
        }

        bool aborted = false;
        int good_samples = 0;
        const int64_t t0 = spindle_io_now_us();
        (void)spindle_io_hall(true, nullptr);
        for (unsigned i = 0; i < APP_SAMPLE_COUNT; ++i) {
            if ((i & 127U) == 127U) { osal_delay_ms(10); } /* 1 full 10ms tick feeds IDLE watchdog */
            const int64_t deadline = t0 + static_cast<int64_t>(i) * APP_SAMPLE_PERIOD_US;
            (void)spindle_io_wait(deadline);
            float rx = 0.0f, ry = 0.0f;
            bool ok = spindle_io_accel(&rx, &ry);
            /* Reject single-sample EMI bus glitches (>3.5g jump in 4ms is non-physical for BO motor) */
            if (ok && i > 0 && (fabsf(rx - x[i - 1]) > 3.5f || fabsf(ry - y[i - 1]) > 3.5f)) {
                ok = false;
            }
            if (ok) {
                x[i] = rx;
                y[i] = ry;
                ++good_samples;
            } else {
                x[i] = (i > 0) ? x[i - 1] : 0.0f;
                y[i] = (i > 0) ? y[i - 1] : 0.0f;
            }
            alarm_tick();
            if (controls(can_run, true)) { aborted = true; break; }
        }
        if (aborted) { continue; }
        (void)spindle_io_wait(t0 + static_cast<int64_t>(APP_SAMPLE_COUNT) * APP_SAMPLE_PERIOD_US);
        int64_t ir_span_us = 0;
        const uint32_t pulses = spindle_io_hall(false, &ir_span_us);

        /* Silent background I2C recovery if a heavy transient noise burst hit the bus:
         * keep the motor spinning and hold the last clean OLED reading! */
        if (good_samples < 32) {
            (void)spindle_io_mpu_init();
            osal_delay_ms(30);
            continue;
        }

        float rpm = 0.0f, features[10];
        const int64_t dsp_start = spindle_io_now_us();
        const bool ok_dsp = spindle_dsp_extract(x, y, pulses, ir_span_us, &rpm, features);
        const int64_t dsp_us = spindle_io_now_us() - dsp_start;
        if (!ok_dsp) {
            osal_delay_ms(30);
            continue;
        }

        /* Fast 3-window (~6s) live healthy calibration with physics-scaled RPM curve */
        if (calibrating) {
            calibration_rpm = rpm;
            calibration_rpm_sum += rpm;
            for (unsigned i = 0; i < 10; ++i) { calibration_sum[i] += features[i]; }
            ++calibration_count;
            if (calibration_count == APP_CAL_WINDOWS) {
                const float avg_rpm = calibration_rpm_sum / static_cast<float>(APP_CAL_WINDOWS);
                for (unsigned i = 0; i < 10; ++i) { baseline[i] = calibration_sum[i] / static_cast<float>(APP_CAL_WINDOWS); }
                engine.setSingleSpeedBaseline(baseline, avg_rpm);
                engine.resetVoter();
                (void)spindle_io_baseline(1, baseline);
                emit("# CAL DONE: healthy baseline active & saved to flash!\n");
                cancel_calibration();
            }
        }

        const int64_t ml_start = spindle_io_now_us();
        SpindleML::DiagResult result = engine.diagnoseRaw(rpm, features, eff_temp, true);
        const int64_t ml_us = spindle_io_now_us() - ml_start;

        (void)spindle_io_temperature(&raw_temp, &temp_at);
        const bool post_live = temp_at != 0 && std::isfinite(raw_temp) &&
                               (spindle_io_now_us() - temp_at <= APP_TEMP_STALE_US);
        const float post_temp = post_live ? raw_temp : APP_TEMP_FALLBACK_C;
        if (post_live && post_temp >= 60.0f) {
            set_motor(0); interlock = true; cancel_calibration();
            result = engine.diagnoseRaw(rpm, features, post_temp, false);
        }

        render(&result, rpm, post_temp, features, nullptr, dsp_us, ml_us);
        osal_delay_ms(10); /* Guarantee IDLE task yields cleanly between windows */

        if (sweep && !interlock && !calibrating) {
            ++sweep_windows;
            if (sweep_windows >= APP_SWEEP_WINDOWS) {
                sweep_windows = 0;
                sweep_index = (sweep_index + 1U) % 3U;
                speed_idx = sweep_index;
                set_motor(speeds[sweep_index]);
            }
        }
    }
}
