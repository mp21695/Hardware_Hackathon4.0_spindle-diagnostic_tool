# Physics-Informed Edge AI Spindle Condition Diagnostics (`Team_20`)

> **Hardware Hackathon 4.0 — Problem Statement 04: Spindle Condition Diagnostics**  
> A low-cost, standalone, retrofit spindle health monitor running **100% on-device on an ESP32-C3 (PCB Cupid Glyph C3)**—combining dual Butterworth band-pass DSP filtering, speed-adaptive baseline normalization, 6-second on-device calibration, Synchronous Zero-Current Motor Blanking, and a two-stage Edge AI engine (Weighted Anomaly Gate + 30-Tree Random Forest) with **`~0.29 ms` inference latency** and **zero cloud or laptop dependency**.

---

## 1. Problem Statement

High-speed spindles used in CNC machines, VMCs, and PCB drilling machines are susceptible to bearing degradation, rotor imbalance, and mechanical looseness. Conventional vibration monitoring systems that rely on **fixed RMS thresholds** generate frequent **false alarms whenever spindle speeds or operating loads change**, leading operators to ignore alerts until catastrophic failure occurs.

**Objective:** Develop a retrofit spindle diagnostic system that correlates vibration signatures with rotational speed and operating conditions, cleanly separates **normal speed/load variations** from **developing mechanical faults**, and delivers clear, actionable health feedback directly at the machine.

---

## 2. Target Users

- **Small & Medium Manufacturing Workshops (MSMEs):** Retrofit predictive maintenance for older CNC mills, lathes, VMCs, and PCB drilling spindles that lack built-in OEM telemetry (at `< ₹3,000` BOM cost vs. `₹50,000+` industrial vibration analyzers).
- **Machine Operators & Shop-Floor Technicians:** Instant visual/audible status (`NORMAL`, `IMBALANCE`, `LOOSENESS`, `CAUSE UNKNOWN`, `OVERHEAT!`) with continuous `0–100%` Health Score and clear operator actions (`CONTINUE`, `Check rotor/mass`, `Tighten mount bolts`) on a local OLED display.
- **Maintenance Engineers & Reliability Teams:** Speed-normalized diagnostic logging (`CSV` over USB Serial) and on-device flash-saved calibration baselines for rapid deployment across different machines without retraining the ML model.
- **Makerspaces, Labs & Desktop CNC Builders:** Lightweight, non-invasive condition monitoring for benchtop routers and spindle rigs.

---

## 3. System Overview & Edge-AI Highlights

| Capability | Implementation | Verified Result |
|---|---|---|
| **Dual Band-Pass DSP Segregation** | 2nd-order Butterworth IIR Bank @ `250 Hz` (`N = 512`): **Sync Band (`1.5–38 Hz`)** for `1×–4×` harmonics + **Non-Sync HF Band (`40–115 Hz`)** for rubbing/impacts | Bit-exact Python ↔ C++ (`float32` max error `5.6e-6`) |
| **Speed-Adaptive Normalization** | Normalizes 10 DSP features against healthy RPM baseline (`IR Tachometer` + `HPS FFT` fallback) | **High-RPM Healthy FAR: `0.00%`** vs. **`100.0%`** fixed RMS |
| **Two-Stage Explainable Edge AI** | **Stage 1:** Weighted Anomaly Score $D$ (`0–100%` Health + OOD `CAUSE UNKNOWN`)<br>**Stage 2:** 30-Tree Random Forest (`NORMAL`, `IMBALANCE`, `LOOSENESS`, `18/30` vote quorum) | **`100.0%` recall** on `IMBALANCE` & `LOOSENESS`; **`100.0%`** OOD `CAUSE UNKNOWN` (`90/90`); **`5/5` on-chip self-test PASS** |
| **Zero False-Alarm Debounce** | `2-of-3` persistence voter (~4 s confirmation window) | Rejects accidental 1-second table bumps while alerting rapidly on sustained faults |
| **On-Device Calibration (NVS)** | Hold `RX` button for 2 s (or auto-calibrates on first boot) → 3 healthy windows (~6 s) saved to ESP32-C3 flash | Plug-and-play adaptation to any table/motor without laptop retraining |
| **EMI-Hardened Firmware I2C** | **Synchronous Zero-Current Motor Blanking** (TB6612FNG High-Z Coast `AIN1=0` during I2C/OLED writes) + 3-sample majority-voted SW I2C | Zero watchdog hangs & zero `MPU6050 ERROR` across `LOW / MID / HIGH` speeds |
| **On-Chip Footprint & Latency** | Pure dependency-free C++ header (`spindle_model.h`, `18.0 KB` source, `276 KB` total firmware binary — `91%` flash free) | **DSP: `~173 ms`**, **30-Tree RF ML: `~0.29 ms` (`290 µs`)** on ESP32-C3 |

---

## 4. Hardware Wiring & Bill of Materials (BOM)

### 4.1 Pin Mapping (`Team_20.zip` Custom PCB — PCB Cupid Glyph C3 / ESP32-C3)

| Peripheral / Module | PCB Ref | Glyph C3 GPIO | Signal / Wiring Notes |
|---|---|---|---|
| **MPU-6050 / MPU-6500 (GY-521)** | `J3` | `GPIO 4` (SDA), `GPIO 5` (SCL) | `J3.8=+3.3V`, `J3.7=GND`, `J3.6=SCL`, `J3.5=SDA`; Addr `0x68/0x69` (accepts `WHO_AM_I` `0x68/0x70/0x71/0x98`), `±8 g`, `250 Hz` |
| **0.96" I2C OLED (`128×64`, SSD1306)** | `U3` | `GPIO 4` (SDA), `GPIO 5` (SCL) | `U3.1=GND`, `U3.2=+3.3V`, `U3.3=SCL`, `U3.4=SDA`; Addr `0x3C`, 180° orientation (`0xA0/0xC0`), full 8-page clear |
| **TB6612FNG Motor Driver** | `U2` | `GPIO 2` (PWMA), `GPIO 3` (AIN1) | **LEDC Timer 0 / Ch 0 (`20 kHz`, 8-bit)**; `AIN2=GND`, `STBY=+3.3V`, `VCC=+3.3V`, `VM=+VIN`, `AO1/AO2 → J5/J4` (BO Motor) |
| **Passive Piezo Buzzer** | `BZ1` | `GPIO 10` | **LEDC Timer 1 / Ch 2 (`2.7 kHz`, 50% duty)** — isolated from Motor Timer 0; `BZ1(+)=GPIO 10`, `BZ1(-)=GND` |
| **DS18B20 Temperature Probe** | `U4` | `GPIO 1` | `U4.1=GND`, `U4.2=DQ (GPIO 1)`, `U4.3=+3.3V`; requires external `4.7 kΩ` pull-up between `DQ` & `+3.3V` |
| **IR Tachometer Sensor** | `J2` | `GPIO 6` | `J2.1=GND`, `J2.2=+3.3V`, `J2.3=OUT` (bodge cut from `U1.21` → `U1.12 GPIO 6`); `30 ms` ISR debounce + HPS FFT fallback |
| **Speed / Calibration Button** | `RX` | `GPIO 20` (`uRx`) | Wired `GPIO 20 → Push-Button → GND` (`INPUT_PULLUP`, active-LOW). Short press: `LOW→MID→HIGH→LOW`; 2 s hold: Calibrate |
| **Status LEDs (Green / Red)** | `D3`, `D4` | `GPIO 8` (D3), `GPIO 9` (D4) | Active-HIGH (`LEDS_ACTIVE_LOW = false`); note `GPIO 9` is ESP32-C3 `BOOT` strapping pin (must remain HIGH on reset) |
| **Power Input & Buck Converter** | `J1`, `U5` | `VBUS` (`U1.19`) | `J1.1=GND`, `J1.2=+VIN` (2× 18650 pack `7.4–8.4 V`) → `U2.VM` + `U5.IN`; `U5 5V OUT → U1.19` |
| **EMI Suppression Caps** | Motor / `J1` | Across Motor / `+VIN`–`GND` | `0.1 µF` (`104`) ceramic across BO motor tabs + `100 µF` (`≥16 V`) electrolytic across `J1` (`+` to Pin 2 `+VIN`, `−` to Pin 1 `GND`) |
| **Optional ACS712 Current Sensor** | — | `GPIO 0` (`ADC1_CH0`) | Not populated (`HAS_ACS712 = false` in `pins.h`); firmware holds normalized current at `1.0` until enabled |

> **Power Safety Rule:** Verify `U5` outputs exactly `5.0 V` before connecting to `VBUS`, and **NEVER power `VBUS` from the battery/buck converter at the same time as laptop USB-C**.

### 4.2 Bill of Materials (BOM)

| # | Component | Qty | Approx. Cost (INR) | Role |
|---|---|---:|---:|---|
| 1 | **PCB Cupid Glyph C3** (ESP32-C3-MINI-1, 4 MB Flash) | 1 | ₹499 | Edge MCU (DSP + 30-Tree Random Forest + HMI) |
| 2 | **MPU-6050 / GY-521** 6-Axis Accelerometer Module | 1 | ₹299 | 250 Hz X/Y vibration sensing (`±8 g`) |
| 3 | **0.96" I2C OLED Display** (`128×64`, SSD1306) | 1 | ₹299 | Live diagnostic dashboard |
| 4 | **Waterproof DS18B20** Temperature Probe + `4.7 kΩ` Resistor | 1 | ₹249 | Thermal overload monitoring (`≥ 60 °C`) |
| 5 | **TB6612FNG** Motor Driver Module (`GM010`) | 1 | ₹199 | `20 kHz` PWM speed control & High-Z quiet blanking |
| 6 | **DC-DC Buck Converter Module** (`GM015`, SY81103) | 1 | ₹199 | Steps 2× 18650 pack (`7.4–8.4 V`) to `5 V` |
| 7 | **IR Reflective Tachometer Sensor** (replaces DRV5032 Hall) | 1 | ₹199 | Shaft RPM sensing (with HPS FFT fallback) |
| 8 | **18650 Li-Ion Cells + Single-Cell Holders** | 2 | ₹496 | Standalone battery power for motor + rig |
| 9 | **Yellow BO Gear Motor (Single Shaft)** + Disc Rig | 1 | ₹129 | Benchtop spindle test rig |
| 10 | **Passive Piezo Buzzer, Green/Red 5 mm LEDs, Tactile Button, `0.1 µF` & `100 µF` Caps, Custom PCB** | 1 set | ₹100 | Audible/visual alerts, speed control & EMI filtering |
| | **Total Prototype Cost** | | **~₹2,670** | *(Excludes unused/optional mic & current sensor)* |

---

## 5. Build, Flash & Operation Instructions

### 5.1 Build & Flash ESP32-C3 Firmware (ESP-IDF v5.5)

1. Switch **battery power OFF** and plug the Glyph C3 into your laptop via USB-C (e.g., `COM3`).
2. Open a Command Prompt (`cmd.exe`) and run:

```bat
call C:\Firmgen\Prereq\Prerequisites\06_ESP-IDF\esp-idf-release-v5.5\export.bat
cd /d C:\Users\muska\OneDrive\Documents\hh4\spindle_diag\spindle_monitor
idf.py set-target esp32c3
idf.py build
idf.py -p COM3 flash
```

### 5.2 Standalone Operation & Demo Controls

- **Power On (Standalone Battery Mode):** Unplug USB-C and switch battery ON. The motor auto-starts at `LOW` (`PWM 110`), loads the calibrated baseline from NVS flash (or auto-calibrates on first boot in ~6 s), and streams live `HP%`, `RPM`, `Temp`, `Status`, `D`, and `RF votes/30` on the OLED.
- **Physical `RX` Button (`GPIO 20`):**
  - **Short press:** Cycles speed **`LOW (110) → MID (150) → HIGH (195) → LOW (110)`** with a brief piezo chirp.
  - **Long press (hold ~2 s):** Runs a fresh **6-second healthy baseline calibration** (`3` windows) on the current surface/rig and commits it to NVS flash.
- **Demonstrating Faults Live (~4–5 s to confirm via 2-of-3 voter):**
  - **Zero-False-Alarm Test:** Tap the rig once briefly (~1 s) → stays **`NORMAL`**.
  - **Imbalance:** Tape a small nut/bolt/coin to one edge of the disc → OLED flags fault + Red LED + `2.7 kHz` buzzer.
  - **Looseness / Non-Sync Impact:** Gently hold a plastic pen/cardboard strip steadily against the spinning disc edge for ~5 s (or loosen the motor mount screw).
- **USB Serial Commands (`115200` baud, optional laptop view):** `0` Stop | `1`/`2`/`3` Low/Mid/High | `w` Auto-sweep | `c` Calibrate | `r` Reset NVS baseline | `l` Toggle CSV logging | `t` Run **5-case On-Chip Self-Test** (`5/5 PASS`).

---

## 6. Current Limitations & Future Work

1. **Benchtop BO Motor vs. Industrial High-Speed Spindle:** Our prototype uses a `60–320 RPM` single-shaft yellow BO plastic gear motor rather than a `10,000–24,000 RPM` steel-bearing CNC spindle. Consequently:
   - Sampling runs at **`250 Hz`** (`125 Hz` Nyquist) over I2C rather than `10–50 kHz` industrial SPI/IEPE accelerometers.
   - A **rolling-element bearing degradation class** was intentionally excluded since the BO motor rig contains no replaceable ball bearings; the architecture's `40–115 Hz` non-synchronous band and `CAUSE UNKNOWN` stage are designed to extend directly to BPFO/BPFI bearing bands on higher-rate hardware.
2. **Synthetic Training + On-Device Adaptation:** The 30-tree Random Forest is trained on physics-informed synthetic time-domain data and adapted to the physical BO motor via on-device NVS baseline calibration (`sigma_scale = 4.5` to absorb plastic gearbox scatter). Collecting a large labeled real-spindle dataset across multiple machines would further sharpen fault boundaries and speed-scaling accuracy.
3. **Brushed-Motor EMI & Tachometer Noise:** Unshielded brushed DC commutator arcing can corrupt I2C lines and induce false IR tachometer edges. We mitigated this in firmware with **Synchronous Zero-Current Motor Blanking**, majority-voted software I2C, and bounded HPS FFT RPM fallback (plus `0.1 µF` / `100 µF` snubber caps in hardware). Industrial brushless/VFD spindles or shielded differential wiring eliminate this issue cleanly.
4. **Deferred Optional Sensors (`ACS712` & Condenser Mic):** The unamplified condenser mic was pruned during feature selection due to ambient hall noise, and the `ACS712` current sensor (`GPIO 0`, `HAS_ACS712 = false`) is not populated on the `Team_20.zip` PCB (firmware retains drop-in support for `NORMAL (LOAD)` discrimination when populated).
5. **Thermal Probe & Enclosure:** `DS18B20` requires an external `4.7 kΩ` pull-up on `GPIO 1` and gracefully falls back to `28.0 °C` when unplugged; production deployment requires direct thermal-paste contact on the spindle bearing housing and an IP-rated dust/coolant-resistant enclosure.
