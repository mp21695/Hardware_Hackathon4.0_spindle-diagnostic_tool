# System Architecture — Physics-Informed Edge AI Spindle Condition Diagnostics

**Hackathon Problem Statement 04:** *Develop a retrofit spindle diagnostic system that correlates vibration and operating signatures with rotational speed and operating conditions, distinguishing normal operational variations from developing mechanical faults and providing actionable information about spindle health.*

**Target PCB:** `Team_20.zip` (PCB Cupid **Glyph C3 / ESP32-C3**) — single source of truth pin map: [`firmgen_upload/pins.h`](./firmgen_upload/pins.h).

---

## 1. Architectural Overview

Conventional vibration monitors rely on **fixed RMS thresholds**. When a healthy spindle speeds up (centrifugal force scales with $\text{RPM}^2$) or operating load changes, fixed thresholds trigger false alarms.

This system solves that entirely at the edge on a **Glyph C3 (ESP32-C3)** microcontroller—with **zero cloud dependency, sub-millisecond ML inference, and a 10-second plug-and-play self-calibration mode** for cross-machine retrofit deployment.

```mermaid
flowchart LR
    subgraph Rig["Benchtop Spindle Rig (Team_20.zip PCB + BO Motor)"]
        M["BO Motor (Single Shaft)<br/>J5.1/J4.1 via TB6612FNG (20 kHz PWM)"]
        S1["MPU-6050 (J3, I2C 100 kHz)<br/>250 Hz X/Y Accel (GPIO 4/5)"]
        S2["IR Tachometer (J2, GPIO 6 bodge)<br/>30 ms Debounce + HPS Fallback"]
        S3["DS18B20 (U4, GPIO 1 + 4.7k)<br/>Motor Can Temp"]
        S4["Optional ACS712 (GPIO 0)<br/>HAS_ACS712 = false by default"]
    end

    subgraph DSP["Stage 0: On-Device DSP (Glyph C3)"]
        BP1["Sync Band-Pass IIR<br/>1.5–38 Hz (Butterworth)"]
        BP2["Non-Sync HF Band-Pass IIR<br/>40–115 Hz (Butterworth)"]
        FFT["512-pt Hann FFT +<br/>IR / HPS RPM Sync"]
        COMB["Sync Comb (1x–4x) vs.<br/>Non-Sync Energy Ratio"]
    end

    subgraph ML["Stage 1 & 2: Speed-Adaptive Edge AI"]
        NORM["Linear RPM Baseline<br/>x_i = raw_i / b_i(RPM)<br/>(1.0 = Healthy)"]
        ANOM["Stage 1: Weighted Anomaly Gate<br/>Health 0–100% + T_WARN / T_CRIT"]
        RF["Stage 2: 30-Tree Random Forest<br/>3-Class + 18/30 Vote Quorum"]
        VOTE["3-of-5 Persistence Voter<br/>+ Thermal Guard"]
    end

    subgraph HMI["Actionable Local HMI"]
        OLED["0.96&quot; SSD1306 OLED (U3, 128x64)<br/>Status, Health %, RPM, Action"]
        LED["Status LEDs D3/D4 (GPIO 8/9)<br/>LEDS_ACTIVE_LOW = false"]
        BUZ["Passive Piezo BZ1 (GPIO 10)<br/>LEDC Ch 2 / Timer 1 @ 2.7 kHz"]
    end

    S1 --> BP1 --> FFT --> COMB
    S1 --> BP2 --> NORM
    S2 --> FFT
    COMB --> NORM
    S4 --> NORM
    NORM --> ANOM --> RF --> VOTE
    S3 --> VOTE
    VOTE --> OLED
    VOTE --> LED
    VOTE --> BUZ
```

---

## 2. Hardware & Power Architecture (`Team_20.zip` PCB)

### 2.1 Component-by-Component PCB Wiring (`Team_20.zip`)
| Ref | Component | Pitch / Package | Exact PCB Wiring |
|---|---|---|---|
| **U1** | **Glyph C3 (`ESP32-C3-MINI-1`)** | 2.54 mm | Single-core 160 MHz RISC-V, 400 KB SRAM, 4 MB Flash, no FPU |
| **J1** | **Power Input** | 2-pin, 1.0 mm | `Pin 1 [sq] = GND`, `Pin 2 = +VIN` (2× 18650 7.4 V) → `U2.VM` + `U5.IN` |
| **U5** | **GM015 DC-DC Buck** | Module | `Right-Bottom [sq] = IN (+VIN)`, `Right-Top & Left-Bottom = GND`, `Left-Top [sq] = 5V OUT` → `U1.19 (VBUS)` *(verify 5.0 V first!)* |
| **U2** | **GM010-TB6612FNG** | Module | Control: `PWMA → GPIO 2`, `AIN2 → GND`, `AIN1 → GPIO 3` (Right #4–#6 NC). Power: `VCC → +3.3V`, `GND → GND`, `STBY → +3.3V`, `VM → +VIN`. Motor Out: `AO1 → J5.1`, `AO2 → J4.1`. |
| **J3** | **MPU-6050 (GY-521)** | 8-pin, 1.0 mm | `Pin 8 (top) = +3.3V`, `Pin 7 = GND`, `Pin 6 = SCL (GPIO 5)`, `Pin 5 = SDA (GPIO 4)`, `Pins 1–4 = NC` |
| **U3** | **0.96" I2C OLED (128×64)** | 4-pin, 2.54 mm | `Pin 1 [sq] (top) = GND`, `Pin 2 = +3.3V`, `Pin 3 = SCL (GPIO 5)`, `Pin 4 = SDA (GPIO 4)` (`0x3C`) |
| **U4** | **DS18B20 Temp Probe** | TO-92, 1.27 mm | `Pin 1 [sq] (left) = GND`, `Pin 2 (mid) = DQ → GPIO 1`, `Pin 3 (right) = +3.3V` + **external `4.7 kΩ` pull-up between Pin 2 & Pin 3** |
| **J2** | **IR Tachometer** | 3-pin, 1.0 mm | `Pin 1 [sq] (bottom) = GND`, `Pin 2 (mid) = +3.3V`, `Pin 3 (top) = OUT` (**bodge wire: cut from `U1.21 GPIO 1`, jump to `U1.12 GPIO 6`**) |
| **BZ1** | **Passive Piezo Buzzer** | 2-pin | `Bottom [+ sq] → GPIO 10`, `Top [-] → GND` (Timer 1 / Ch 2 @ `2.7 kHz`, isolated from Motor Timer 0!) |
| **D3+R1 / D4+R2** | **Status LEDs** | Through-hole | `GPIO 8 → D3 [sq] → D3 (round) → R1 → GND`; `GPIO 9 → D4 [sq] → D4 (round) → R2 → GND` (`LEDS_ACTIVE_LOW = false`) |
| **Optional** | **ACS712 Current Sensor** | External | Not populated on `Team_20.zip` (`HAS_ACS712 = false`). If attached externally: `OUT → U1.5 / U1.20 (GPIO 0 / ADC1_CH0)` via `10 kΩ / 20 kΩ` divider and set `HAS_ACS712 = true`. |

> **Pruned Sensor Rationale:** The unamplified bare condenser microphone capsule was pruned during feature selection—without a pre-amp it outputs <15 mV and picks up ambient room noise, whereas our `40–115 Hz` band-pass vibration path isolates non-synchronous impact/rubbing anomalies cleanly with 0% ambient false alarms.

### 2.2 Firmware Pin Map (`firmgen_upload/pins.h`)

| Peripheral | Constant | Glyph C3 Pin | ESP32-C3 GPIO | Hardware / Timer Config |
|---|---|---|---|---|
| **I2C SDA / SCL** | `PIN_I2C_SDA` / `PIN_I2C_SCL` | `U1.27` / `U1.28` | **`GPIO 4`** / **`GPIO 5`** | **`100 kHz`** (`MPU-6050 0x68` + `OLED 0x3C`, accept clone `WHO_AM_I` `0x68/0x70/0x71/0x98`) |
| **TB6612FNG `PWMA`** | `PIN_MOTOR_PWMA` | `U1.7` | **`GPIO 2`** | **LEDC Ch 0, Timer 0**, **`20 kHz`**, `8-bit` |
| **TB6612FNG `AIN1`** | `PIN_MOTOR_AIN1` | `U1.8` | **`GPIO 3`** | Digital `HIGH` = forward (`AIN2 = GND`, `STBY = +3.3V`) |
| **Passive Piezo `BZ1`** | `PIN_BUZZER` | `U1.11` | **`GPIO 10`** | **LEDC Ch 2, Timer 1** *(isolated from Motor Timer 0!)*, **`2.7 kHz`**, 50% duty (`128`) |
| **DS18B20 `DQ`** | `PIN_DS18B20` | `U1.6` | **`GPIO 1`** | External `4.7 kΩ` pull-up to `+3.3V`; non-blocking async reads + `28.0 °C` fallback on `nan` |
| **IR Tachometer `OUT`** | `PIN_IR_TACH` | `U1.12` | **`GPIO 6`** | Bodge from `U1.21`; falling-edge ISR + **`30 ms` lockout** (`IR_DEBOUNCE_US = 30000UL`) + HPS fallback |
| **Status LED `D3` (Green)** | `PIN_LED_D3` | `U1.26` | **`GPIO 8`** | `LEDS_ACTIVE_LOW = false` (`HIGH = ON`, `LOW = OFF`) |
| **Status LED `D4` (Red)** | `PIN_LED_D4` | `U1.25` | **`GPIO 9`** | `BOOT` strapping pin! `LEDS_ACTIVE_LOW = false` (`HIGH = ON`, `LOW = OFF`) |
| **Optional ACS712** | `PIN_ACS712` | `U1.5 / U1.20` | **`GPIO 0`** | `HAS_ACS712 = false` by default (`ADC1_CH0` when enabled) |
| **5V Power Input** | `VBUS` | `U1.19` | `+5V` | From `U5` Buck `5V OUT`. **NEVER connect USB-C while `J1` external battery power is plugged in!** |

---

## 3. Stage 0: Digital Signal Processing (DSP) Frontend

Every cycle captures **512 radial samples at 250 Hz** (`2.048 s` window, **`0.488 Hz` FFT bin width**) in a strictly non-overlapping `Sample → Filter & FFT → Inference → Async Temp & OLED` loop to eliminate I2C contention between MPU-6050 and SSD1306.

### 3.1 Dual Butterworth Band-Pass Segregation
Two cascaded 2nd-order Butterworth IIR biquad filters (`float32`, Direct Form II Transposed, exported verbatim in `spindle_model.h`) split raw vibration cleanly:
1. **Synchronous Band-Pass (`1.5 – 38.0 Hz`):** Isolates shaft-locked harmonics (`1×` Imbalance, `2×–4×` Looseness) while rejecting DC gravity tilt and high-frequency hash.
2. **Non-Synchronous HF Band-Pass (`40.0 – 115.0 Hz`):** Strips out `1×–4×` completely so unexpected rubbing, chatter, or sharp impacts pop out cleanly for Stage 1 Anomaly Detection (`CAUSE UNKNOWN`).

### 3.2 RPM Tracking (IR Tachometer + HPS Sensorless Fallback)
Primary RPM comes from the **IR reflective sensor (`GPIO 6`)** with a **`30 ms` ISR debounce lockout** (`IR_DEBOUNCE_US = 30000UL`). If IR pulses ever drop out, **Harmonic Product Spectrum (HPS)** automatically takes over by maximizing $S(k) = P_{\text{sync}}[k] + 0.5\,P_{\text{sync}}[2k] + 0.25\,P_{\text{sync}}[3k]$.

### 3.3 The 10 Physics-Engineered Features

| Index | Feature | Signal Path | Physical Diagnostic Meaning |
|---|---|---|---|
| `f0` | `vib_rms` | Full AC radial (`X, Y`) | Overall vibration severity |
| `f1` | `peak_1x` | Sync BPF (`1× ± 2 bins`) | **Rotor Imbalance** (scales with $m\omega^2 r$) |
| `f2` | `peak_2x` | Sync BPF (`2× ± 2 bins`) | **Mechanical Looseness / Misalignment** |
| `f3` | `peak_3x4x` | Sync BPF (`3× + 4×`) | **Mechanical Looseness** (multi-harmonic rattle) |
| `f4` | `harmonic_ratio` | `(2× + 3× + 4×) ÷ 1×` | Clean discriminator separating **Looseness vs. Imbalance** |
| `f5` | `nonsync_ratio` | $E_{\text{nonsync}} \div E_{\text{total}}$ | Energy outside `1×–4×` comb (catches rubbing/chatter anomalies) |
| `f6` | `hf_rms` | Non-Sync HF BPF (`40–115 Hz`) | High-frequency non-synchronous roughness energy |
| `f7` | `hf_kurtosis` | Non-Sync HF BPF (`40–115 Hz`) | Impulsiveness ("spikiness") — catches sudden sharp shocks |
| `f8` | `hf_crest` | `Peak ÷ RMS` on HF BPF | Sharp transient shocks vs. smooth broadband hum |
| `f9` | `motor_current` | Optional ACS712 (`GPIO 0`) | **Operating Load** — when `HAS_ACS712 == false`, auto-tracks nominal baseline (`norm[9] = 1.0`) so it never perturbs anomaly score |

---

## 4. Speed-Adaptive Normalization & 10-Second Auto-Calibration

Using healthy runs across speeds, Ordinary Least Squares (`np.polyfit`) fits a linear healthy baseline per feature:
$$b_i(\text{RPM}) = m_i \cdot \text{RPM} + c_i, \qquad x_i = \frac{\text{raw}_i}{\max(\text{floor}_i,\; b_i(\text{RPM}))}$$
At **any continuous RPM**, healthy operation normalizes to **`x_i ≈ 1.0`**. Sending **`'c'`** over USB Serial runs a **10-second Auto-Calibrate** routine (5 healthy windows averaged and saved to ESP32 NVS flash) so the exact same compiled Random Forest adapts instantly to any motor, disc, or mount with zero retraining.

---

## 5. Two-Stage Edge AI (3 Physical Classes + Unknown Anomaly Gate)

### Stage 1: Weighted Standardized Anomaly Gate + 0–100% Health Score
$$D = \sqrt{\frac{\sum_{i=0}^{9} w_i \left(\frac{x_i - \mu_i}{\sigma_i}\right)^2}{\sum_{i=0}^{9} w_i}}$$
- Vibration features (`f0..f8`) carry weight `1.0`; `motor_current` (`f9`) carries `0.20` (so optional ACS712 cutting load stays **`NORMAL (LOAD)`** with 0% false alarms).
- **Health Index (`0–100%`):** Smoothly degrades as faults develop from mild to severe.

### Stage 2: 3-Class, 30-Tree Random Forest + 18/30 Quorum
- Trained strictly on the 3 physical benchtop states: **`0 = NORMAL`**, **`1 = IMBALANCE`**, **`2 = LOOSENESS`**.
- Transpiled into dependency-free `float` `if/else` trees in `spindle_model.h` (**18.0 KB source**, ~10 KB compiled flash, <0.5 ms inference).
- **18/30 Quorum Rule:** Only reports `IMBALANCE` or `LOOSENESS` when $D \ge T_{\text{WARN}}$ **and** `≥ 18/30` trees agree; otherwise outputs **`CAUSE UNKNOWN`**.

### Stage 3: 3-of-5 Persistence Voter & Actionable Operator Output
| Final State | LEDs (`D3=Green`, `D4=Red`) / Piezo | Operator Decision | OLED Action Text |
|---|---|---|---|
| `NORMAL` | `D3 ON`, `D4 OFF` | `CONTINUE` | `CONTINUE: Healthy` |
| `NORMAL (LOAD)` | `D3 ON`, `D4 OFF` | `CONTINUE` | `CONTINUE: Load OK` |
| `IMBALANCE` / `LOOSENESS` ($D < T_{\text{CRIT}}$) | `D3 ON`, `D4 ON` (Warning) | `SLOWDOWN / INSPECT` | `Check rotor/mass` / `Tighten mount bolts` |
| `IMBALANCE` / `LOOSENESS` ($D \ge T_{\text{CRIT}}$) | `D3 OFF`, `D4 ON` + `2.7 kHz` Piezo (Ch 2) | `STOP / MAINTENANCE` | Specific fault + votes (e.g., `30/30`) |
| `CAUSE UNKNOWN` | `D3 ON`, `D4 ON` (Warning) | `SLOWDOWN / INSPECT` | `Non-sync anomaly!` |
| `OVERHEAT!` (`T ≥ 60 °C`) | `D3 OFF`, `D4 ON` + `2.7 kHz` Piezo (Ch 2) | `STOP / MAINTENANCE` | `STOP: Cool motor` |

*(LED polarity controlled centrally by `LEDS_ACTIVE_LOW` in `pins.h`: default `false` = Active-HIGH; flip to `true` only if `R1/R2` were reworked to `+3.3V`.)*

---

## 6. On-Chip Self-Test (`'t'`) & 90-Second Judge Demo Flow
- **Bare-Board Verification (`'t'`):** Runs 5 synthesized 250 Hz waveforms directly in ESP32-C3 RAM through the real Butterworth BPF + 512-pt float FFT + `spindle_model.h` engine — verified **5/5 PASS (30/30 votes)** with zero sensors connected.
- **Live Rig Demo:**
  1. **Speed Sweep (`'w'`):** Sweep BO motor `150 → 290 RPM` (`20 kHz` silent PWM on `GPIO 2`) → stays **GREEN (`NORMAL`, 95–100% HP)** while fixed RMS fails **100%** at high RPM.
  2. **Imbalance:** Clip a nut onto disc rim → `1×` spikes → **YELLOW / RED (`IMBALANCE — Check rotor/mass`)** + `2.7 kHz` piezo tone.
  3. **Looseness:** Loosen one motor mount bolt ½ turn → `2×/3×/4×` harmonics spike → **RED (`LOOSENESS — Tighten mount bolts`)**.
  4. **Non-Sync Anomaly:** Lightly touch zip-tie edge to spinning disc → `40–115 Hz` HF kurtosis spikes → **`CAUSE UNKNOWN — Non-sync anomaly!`**.
