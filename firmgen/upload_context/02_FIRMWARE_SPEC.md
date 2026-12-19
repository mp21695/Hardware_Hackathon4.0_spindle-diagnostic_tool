# Firmware Functional & DSP/ML Specification — Team_20.zip PCB (For FirmGen)

## 1. Objective
Generate clean, modular **ESP-IDF (C++ `main.cpp`)** firmware for the **Glyph C3 (ESP32-C3)** on the **`Team_20.zip` PCB**, directly `#include`-ing BOTH uploaded headers unchanged:
- `"pins.h"` (exact GPIO, LEDC timer/channel, polarity, and optional ACS712 configuration)
- `"spindle_model.h"` (Butterworth IIR Band-Pass filters, speed-adaptive baseline engine, Weighted Anomaly Gate, 3-Class 30-Tree Random Forest, 3-of-5 persistence voter)

## 2. Startup Sequence (Safety-First + Timer Isolation)
1. Immediately initialize `PIN_LED_D3 (GPIO 8)` and `PIN_LED_D4 (GPIO 9)` to **OFF** (`LEDS_ACTIVE_LOW ? 1 : 0`), `PIN_MOTOR_AIN1 (GPIO 3) = 0`, Motor LEDC (**Timer 0, Channel 0**, `20 kHz`, 8-bit) duty = `0`, and Buzzer LEDC (**Timer 1, Channel 2**, `2.7 kHz`, 8-bit) duty = `0`.
   - **CRITICAL:** Motor (`LEDC_TIMER_0`, `MOTOR_LEDC_CH = 0`, `20 kHz`) and Buzzer (`LEDC_TIMER_1`, `BUZZER_LEDC_CH = 2`, `2.7 kHz`) MUST live on **separate LEDC timers** so buzzing never changes motor PWM frequency!
2. If `HAS_ACS712` is `true`, auto-zero `acs_zero_mv` by averaging 256 calibrated `ADC1_CH0` (`PIN_ACS712 = GPIO 0`) samples while motor is stopped.
3. Initialize I2C (`PIN_I2C_SDA = 4`, `PIN_I2C_SCL = 5`, **`I2C_HZ = 100000`**), probe `SSD1306` (`0x3C`, **`128×64`**) and `MPU-6050` (`0x68`, accepting `WHO_AM_I ∈ {0x68, 0x70, 0x71, 0x98}`, DLPF `0x1A=0x02`, `±8g` `0x1C=0x10`).
4. Initialize 1-Wire `DS18B20` on `PIN_DS18B20 (GPIO 1)` asynchronously (graceful `28.0 °C` fallback + periodic retry if `nan`/disconnected — never block or hide OLED!).
5. Configure IR tachometer falling-edge ISR on `PIN_IR_TACH (GPIO 6)` (`INPUT_PULLUP`) with **`IR_DEBOUNCE_US = 30000UL`** (`30 ms` lockout via `esp_timer_get_time()`).
6. Load any saved custom baseline from ESP32 NVS flash (`nvs_flash`). Start motor stopped (`0`) or at default `MID` (`195`) controllable over USB Serial/JTAG (`115200` baud).

## 3. Non-Overlapping Real-Time Execution Cycle (~2.15 s / cycle)

### Phase A — Deterministic Sampling (`2.048 s`)
1. Sample `N = 512` radial accel pairs `(ax[i], ay[i])` from MPU-6050 at exact `4000 µs` intervals (`250 Hz` via `esp_timer_get_time()`), converting int16 to `g` (`/ 4096.0f`). Auto-recover I2C if excessive NACKs occur.
2. Simultaneously count IR pulses via `IRAM_ATTR` ISR (`30 ms` lockout, `1` mark/rev).
3. If `HAS_ACS712` is `true`, sample `PIN_ACS712` (`GPIO 0`) 256 times across the window and compute `motor_current = fmaxf(0.02f, fabsf(avg_mv - acs_zero_mv) / 123.3f)`. If `HAS_ACS712` is `false`, set `motor_current = SpindleML::DEFAULT_SLOPE[9] * rpm + SpindleML::DEFAULT_INTERCEPT[9]` (nominal baseline so `norm[9] == 1.0` at every speed).

### Phase B — On-Device DSP & 10-Feature Extraction (`< 25 ms`, pure `float32`)
Compute the exact 10 raw features matching `spindle_model.h`:
1. Remove DC gravity offset from `ax[512]` and `ay[512]`; compute **`f0 (vib_rms)`** `= sqrtf(mean(ax_ac^2 + ay_ac^2))`.
2. **Dual Butterworth Band-Pass Filtering:**
   - `SpindleML::filterSyncBand(ax_ac, ax_sync, 512)` & `ay_sync` (`1.5–38 Hz`)
   - `SpindleML::filterNonSyncHFBand(ax_ac, ax_hf, 512)` & `ay_hf` (`40–115 Hz`)
3. **Non-Synchronous HF Impact Features (`f6, f7, f8`)** on indices `32..511`:
   - `f6 (hf_rms)`: `sqrtf(mean(ax_hf^2 + ay_hf^2)) + 1e-6f`
   - `f8 (hf_crest)`: `max(sqrtf(ax_hf^2 + ay_hf^2)) / hf_rms`
   - `f7 (hf_kurtosis)`: 4th standardized moment of `c[i] = ax_hf[i] + ay_hf[i]`
4. **In-Place 512-Point Radix-2 `float` Hann FFT:**
   - Radial magnitude spectra `P_full[256]` (from `ax_ac, ay_ac`) and `P_sync[256]` (from `ax_sync, ay_sync`), scaled by `2.0f / 512.0f`.
5. **RPM Fusion (Primary IR Sensor + HPS FFT Fallback):**
   - If IR counted `>= 2` debounced pulses (`80..600 RPM`), compute `rpm = (pulses / (1.0f * 2.048f)) * 60.0f` and `k_1x = roundf((rpm / 60.0f) / (250.0f / 512.0f))`.
   - Else fall back to **Harmonic Product Spectrum (HPS)** over `k = 3..20`: `S(k) = P_sync[k] + 0.50f*P_sync[2*k] + 0.25f*P_sync[3*k]`.
6. **Synchronous Comb & Non-Sync Energy Ratio (`f1..f5`):**
   - On `P_sync` (`±2 bins` around `1×..4×`): `f1 (peak_1x)`, `f2 (peak_2x)`, `f3 (peak_3x4x) = p3x + p4x`, `f4 (harmonic_ratio) = (p2x + p3x + p4x) / (p1x + 1e-4f)`.
   - On `P_full` (bins `3..255`): `f5 (nonsync_ratio) = max(0.0f, e_total - e_sync) / (e_total + 1e-9f)`.
7. **`f9 (motor_current)`:** live ACS712 Amps (when `HAS_ACS712 == true`) or nominal RPM baseline (when `false`).

### Phase C — Two-Stage Edge AI Inference (`< 0.5 ms`)
- `SpindleML::DiagResult res = engine.diagnoseRaw(rpm, raw_feat, temp_c, true);`
- States: `NORMAL`, `NORMAL (LOAD)`, `IMBALANCE`, `LOOSENESS`, `CAUSE UNKNOWN`, `OVERHEAT!`.

### Phase D — Async DS18B20, LEDs (`D3/D4`), Passive Piezo (`BZ1`), 128×64 OLED & Serial (`< 35 ms`)
1. **DS18B20 (`GPIO 1`):** Read previous async conversion (if invalid/`nan`, keep last valid or `28.0 °C` and retry periodically), start next conversion.
2. **LEDs (`PIN_LED_D3 = GPIO 8` Green, `PIN_LED_D4 = GPIO 9` Red, respecting `LEDS_ACTIVE_LOW = false`) & Passive Piezo (`PIN_BUZZER = GPIO 10`, LEDC Timer 1 / Ch 2 @ `2.7 kHz`):**
   - `SEV_GREEN`: `D3 ON`, `D4 OFF`, Buzzer duty = `0`
   - `SEV_YELLOW`: `D3 ON`, `D4 ON` (Warning), Buzzer duty = `0`
   - `SEV_RED`: `D3 OFF`, `D4 ON`, Buzzer duty = **`128` (50% @ `2.7 kHz`) for 200 ms**, then `0`
3. **0.96" OLED (`128×64`):**
   - Line 1: `SPINDLE AI  HP:96%`
   - Line 2: `RPM:220  T:29.4C` *(or `R:220 I:0.24A T:29C` if `HAS_ACS712`)*
   - Line 3: `>> NORMAL` / `IMBALANCE` / `LOOSENESS` / `CAUSE UNKNOWN`
   - Line 4: `res.action`
   - Line 5: `D:0.84 RF:30/30 P:195`
4. **USB Serial JTAG Commands (`115200` baud):**
   - `'0'/'1'/'2'/'3'`: Motor PWM `STOP (0) / LOW (140) / MID (195) / HIGH (250)`
   - `'w'`: Toggle automated `LOW → MID → HIGH` speed-sweep demo
   - `'c'`: **10-Second Auto-Calibrate** (average 5 healthy windows → `engine.setSingleSpeedBaseline()` + save to NVS flash)
   - `'z'`: Re-zero ACS712 offset (when `HAS_ACS712 == true`)
   - `'r'`: Reset baseline to compiled defaults
   - `'l'`: Toggle CSV feature logger mode
   - `'t'`: **On-Chip Self-Test Mode (works on bare Glyph C3 with NO sensors connected!):**
     - Must remain responsive even when `MPU-6050`/`DS18B20`/`OLED` are disconnected (poll Serial during MPU retry loop).
     - Uses a temporary `SpindleML::SpindleEngine` (default compiled baseline, `use_voter = false`) so NVS calibration is untouched.
     - Synthesizes 512-sample (`250 Hz`, `220 RPM`, `f1 = 3.667 Hz`) waveforms directly in ESP32-C3 RAM with healthy base (`a1=0.045, a2=0.014, a3=0.008, a4=0.006 g`, `0.012 g` gear ripple @ `18*f1`, Gaussian noise `std = 0.022 g` via sum of 3 uniform LCG draws `* 0.022f`), runs the real on-chip `filterSyncBand()`, `filterNonSyncHFBand()`, 512-pt float FFT, and `diagnoseRaw()` on 5 verified cases:
       1. `NORMAL` (base healthy vib, `I=0.27 A`) → expect `NORMAL` (`D ~ 1.38`)
       2. `NORMAL_LOAD` (base healthy vib, `I=0.55 A`) → expect `NORMAL (LOAD)` (`D ~ 1.72`)
       3. `IMBALANCE` (`a1+=0.24 g`, `I=0.30 A`) → expect `IMBALANCE` (`30/30` votes)
       4. `LOOSENESS` (`a1+=0.03, a2+=0.11, a3+=0.09, a4+=0.07 g`, `I=0.30 A`) → expect `LOOSENESS` (`30/30` votes)
       5. `NON_SYNC_IMPACT` (`80 Hz` damped bursts @ `3.57 * f1`, `amp=0.30 g`, `tau=0.010 s`, `I=0.40 A`) → expect `CAUSE UNKNOWN` (`D ~ 12.34`)
     - Prints PASS/FAIL summary table with DSP+ML execution time (ms), `D`, `HP%`, label, and `RF votes/30`.
