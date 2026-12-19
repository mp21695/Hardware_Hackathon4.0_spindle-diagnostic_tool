# Spindle Condition Diagnostic Tool (`Team_20`)

> **Hardware Hackathon 4.0 — Problem Statement 04: Spindle Condition Diagnostics**  
> A low-cost, standalone, retrofit spindle condition monitoring system running **100% on-device on an ESP32-C3 (PCB Cupid Glyph C3)**—combining dual Butterworth band-pass DSP filtering, speed-adaptive baseline normalization, 6-second on-device calibration, Synchronous Zero-Current Motor Blanking, and a two-stage Edge AI engine (Weighted Anomaly Gate + 30-Tree Random Forest) with **`~0.29 ms` inference latency** and **zero cloud or laptop dependency**.

---

## Quick Navigation (Submission Deliverables)

| Deliverable | Repository Location | Status |
|---|---|---|
| **Full Architecture & DSP Math** | [ARCHITECTURE.md](./ARCHITECTURE.md) | Included |
| **ESP-IDF Firmware (ESP32-C3)** | [firmware/spindle_monitor/](./firmware/spindle_monitor/) & [spindle_model.h](./firmware/sources/spindle_model.h) | Included (Flashed & Verified) |
| **ML Pipeline & Jupyter Notebook** | [ml_pipeline/](./ml_pipeline/) ([spindle_ml_pipeline.ipynb](./ml_pipeline/spindle_ml_pipeline.ipynb)) | Included |
| **CraftifAI FirmGen Chat Export** | [firmgen/chat-c65bbe4e-88cc-4200-a88f-6a4a56e79fb1.html](./firmgen/chat-c65bbe4e-88cc-4200-a88f-6a4a56e79fb1.html) | Included (71 messages) |
| **FirmGen Task List & Iteration Screenshots** | [firmgen/screenshots/](./firmgen/screenshots/) | Included (4 screenshots) |
| **PCB Schematics & Design Files** | [pcb/](./pcb/) ([Schematic PDF](./pcb/spindle_controller_schematic_and_connections.pdf)) | Schematics included *(add KiCad source + Gerbers)* |
| **3D / CAD Enclosure & Spindle Rig** | [cad/spindlefinal.stp](./cad/spindlefinal.stp), [cad/housingfinal.stp](./cad/housingfinal.stp) (+ `.stl`) | Included (`.STP` + `.STL`) |
| **Hardware & Team Photos** | [media/photos/](./media/photos/) | *Add 4–6 prototype + team group photos* |
| **Demo Video (1–2 min)** | *[Insert YouTube / Drive Demo Video URL Here](#9-demo-video--project-photos)* | *Add recorded video link* |

---

## 1. Problem Statement

High-speed spindles used in CNC machines, VMCs, and PCB drilling machines are susceptible to bearing degradation, rotor imbalance, and mechanical looseness. Conventional vibration monitoring systems that rely on **fixed RMS thresholds** generate frequent **false alarms whenever spindle speeds or operating loads change**, leading operators to ignore warnings until costly downtime or spindle failure occurs.

**Our Goal:** Build a retrofit, low-cost spindle diagnostic device that correlates vibration signatures with rotational speed and operating conditions, cleanly separates **normal speed/load variations** from **developing mechanical faults**, and provides immediate, actionable health status right at the machine.

---

## 2. Target Users

- **Small & Medium Manufacturing Workshops (MSMEs):** Affordable (`~₹2,670` prototype BOM) retrofit predictive maintenance for older CNC mills, VMCs, lathes, and PCB drilling machines lacking OEM vibration telemetry.
- **Machine Operators & Shop-Floor Technicians:** Clear, real-time local diagnostics on a `0.96"` OLED + Green/Red LEDs + `2.7 kHz` buzzer (`NORMAL`, `IMBALANCE`, `LOOSENESS`, `CAUSE UNKNOWN`, `OVERHEAT!`) with continuous `0–100%` Health Score and direct actions (`CONTINUE`, `Check rotor/mass`, `Tighten mount bolts`).
- **Maintenance & Reliability Engineers:** On-device 6-second NVS baseline calibration for cross-machine adaptation without retraining, plus USB Serial CSV feature logging for trend analysis.
- **Makerspaces, Research Labs & Desktop CNC Users:** Compact, non-invasive condition monitor for benchtop spindles and motor rigs.

---

## 3. System Architecture & Verified Benchmarks

| Stage / Feature | Implementation | Verified Result |
|---|---|---|
| **Stage 0 — Dual Butterworth Band-Pass DSP** | 2nd-order Butterworth IIR Bank @ `250 Hz` (`N = 512`): **Sync Band (`1.5–38 Hz`)** isolates `1×–4×` harmonics; **Non-Sync HF Band (`40–115 Hz`)** isolates rubbing/impacts | Bit-exact Python ↔ C++ (`float32` max error `5.6e-6`) |
| **Speed-Adaptive Normalization** | Normalizes 10 DSP features against healthy RPM baseline (`IR Tachometer` on `GPIO 6` + `HPS FFT` fallback) | **High-RPM Healthy FAR: `0.00%`** vs. **`100.0%`** fixed RMS |
| **Stage 1 — Weighted Anomaly Gate** | Weighted Mahalanobis-style score $D$ → continuous `0–100%` Health Score + catches unknown non-synchronous faults (`CAUSE UNKNOWN`) | **`100.0%`** unseen non-sync impact/rub recall (`90/90`, mean $D = 13.88$) |
| **Stage 2 — 30-Tree Random Forest** | 3-class pure-C++ forest (`NORMAL`, `IMBALANCE`, `LOOSENESS`; `18/30` vote quorum) + `2-of-3` persistence debounce (~4 s) | **`100.0%`** recall on `IMBALANCE` & `LOOSENESS`; **`5/5` on-chip self-test PASS** (`30/30` tree votes) |
| **On-Device Calibration (NVS Flash)** | Hold `RX` button 2 s (or auto-calibrates on first boot) → learns 3 healthy windows (~6 s) and persists to ESP32-C3 flash | Live healthy rig verified: **`NORMAL`, `HP: 96–100%`, `D: 0.23–1.29`, `RF: 29–30/30`** |
| **EMI-Hardened Firmware I2C** | **Synchronous Zero-Current Motor Blanking** (pulses TB6612FNG to High-Z Coast `AIN1=0` during I2C/OLED writes) + 3-sample majority-voted SW I2C | Zero watchdog hangs & zero `MPU6050 ERROR` across `LOW / MID / HIGH` speeds |
| **Measured On-Chip Footprint & Latency** | `spindle_model.h` (`18.0 KB` source); full ESP-IDF binary `276 KB` (`91%` of 3 MB app partition free) | **DSP: `~173 ms`**, **30-Tree RF ML: `~0.29 ms` (`284–313 µs`)** on ESP32-C3 |

![DSP Synchronous vs Non-Synchronous Segregation](./ml_pipeline/results/dsp_segregation_demo.png)

---

## 4. Hardware Wiring, PCB & Bill of Materials (BOM)

### 4.1 Pin Mapping (`Team_20.zip` Custom PCB — PCB Cupid Glyph C3 / ESP32-C3)

| Peripheral / Module | PCB Ref | Glyph C3 GPIO | Wiring & Peripheral Notes |
|---|---|---|---|
| **MPU-6050 / MPU-6500 (GY-521)** | `J3` | `GPIO 4` (SDA), `GPIO 5` (SCL) | `J3.8=+3.3V`, `J3.7=GND`, `J3.6=SCL`, `J3.5=SDA`; `0x68/0x69` (accepts `WHO_AM_I` `0x68/0x70/0x71/0x98`), `±8 g`, `250 Hz` |
| **0.96" I2C OLED (`128×64`, SSD1306)** | `U3` | `GPIO 4` (SDA), `GPIO 5` (SCL) | `U3.1=GND`, `U3.2=+3.3V`, `U3.3=SCL`, `U3.4=SDA`; `0x3C`, 180° orientation (`0xA0/0xC0`), full 8-page clear |
| **TB6612FNG Motor Driver (`GM010`)** | `U2` | `GPIO 2` (PWMA), `GPIO 3` (AIN1) | **LEDC Timer 0 / Ch 0 (`20 kHz`, 8-bit)**; `AIN2=GND`, `STBY=+3.3V`, `VCC=+3.3V`, `VM=+VIN`, `AO1/AO2 → J5/J4` |
| **Passive Piezo Buzzer** | `BZ1` | `GPIO 10` | **LEDC Timer 1 / Ch 2 (`2.7 kHz`, 50% duty)** — strictly isolated from Motor Timer 0; `BZ1(+)=GPIO 10`, `BZ1(-)=GND` |
| **DS18B20 Temperature Probe** | `U4` | `GPIO 1` | `U4.1=GND`, `U4.2=DQ (GPIO 1)`, `U4.3=+3.3V` + external `4.7 kΩ` pull-up (`DQ` to `+3.3V`); non-blocking bit-banged 1-Wire |
| **IR Reflective Tachometer** | `J2` | `GPIO 6` | `J2.1=GND`, `J2.2=+3.3V`, `J2.3=OUT` (bodge jumped to `U1.12 GPIO 6`); `30 ms` ISR debounce + HPS FFT fallback |
| **Speed / Calibration Push-Button** | `RX` | `GPIO 20` (`uRx`) | `GPIO 20 → Button → GND` (`INPUT_PULLUP`, active-LOW). Short press: `LOW→MID→HIGH→LOW`; 2 s hold: 6 s calibration |
| **Status LEDs (`D3` Green / `D4` Red)** | `D3`, `D4` | `GPIO 8` (D3), `GPIO 9` (D4) | Active-HIGH (`LEDS_ACTIVE_LOW = false`); note `GPIO 9` is ESP32-C3 `BOOT` strapping pin |
| **Power Input & Buck Converter** | `J1`, `U5` | `VBUS` (`U1.19`) | `J1.1=GND`, `J1.2=+VIN` (2× 18650 `7.4–8.4 V`) → `U2.VM` + `U5.IN`; `U5 5V OUT → U1.19` |
| **EMI Suppression Capacitors** | Motor / `J1` | Motor tabs / `+VIN`–`GND` | `0.1 µF` (`104`) ceramic across BO motor tabs + `100 µF` (`≥16 V`) electrolytic across `J1` (`+` to Pin 2, `−` to Pin 1) |
| **Optional ACS712 Current Sensor** | — | `GPIO 0` (`ADC1_CH0`) | Deferred on final PCB (`HAS_ACS712 = false` in `pins.h`); firmware retains drop-in support |

> **Power Safety Precaution:** Always verify `U5` outputs `5.0 V` before connecting to `VBUS`, and **NEVER connect laptop USB-C while `J1` battery / Buck `5V → VBUS` is powered**.

### 4.2 PCB & Schematic Links

- **Schematic & Connections PDF:** [pcb/spindle_controller_schematic_and_connections.pdf](./pcb/spindle_controller_schematic_and_connections.pdf)
- **KiCad Schematic (`Team_20.zip`):** [pcb/kicad_schematic_team20.jpg](./pcb/kicad_schematic_team20.jpg)
- **System Block & Wiring Diagram:** [pcb/system_wiring_diagram.jpg](./pcb/system_wiring_diagram.jpg)
- **PCB Source & Gerber Folder:** [pcb/](./pcb/) *(upload KiCad `.kicad_sch`, `.kicad_pcb`, and Gerber `.zip` here)*

<p align="center">
  <img src="./pcb/kicad_schematic_team20.jpg" alt="Team_20 KiCad Schematic" width="760"/>
</p>

### 4.3 Bill of Materials (BOM)

| # | Component | Qty | Cost (INR) | Purpose |
|---|---|---:|---:|---|
| 1 | **PCB Cupid Glyph C3** (ESP32-C3-MINI-1, 4 MB Flash) | 1 | ₹499 | Edge MCU (DSP + 30-Tree Random Forest + HMI) |
| 2 | **MPU-6050 / GY-521** 6-Axis Accelerometer Module | 1 | ₹299 | 250 Hz X/Y vibration sensing (`±8 g`) |
| 3 | **0.96" I2C OLED Display** (`128×64`, SSD1306) | 1 | ₹299 | Live diagnostic dashboard |
| 4 | **Waterproof DS18B20** Temperature Probe + `4.7 kΩ` Pull-Up | 1 | ₹249 | Thermal overload protection (`≥ 60 °C`) |
| 5 | **TB6612FNG** Dual Motor Driver (`GM010`) | 1 | ₹199 | `20 kHz` PWM drive & High-Z quiet blanking |
| 6 | **DC-DC Buck Converter** (`GM015`, SY81103) | 1 | ₹199 | Steps 2× 18650 pack (`7.4–8.4 V`) to `5.0 V` |
| 7 | **IR Reflective Tachometer Sensor** | 1 | ₹199 | Optical shaft RPM tracking (with HPS fallback) |
| 8 | **18650 Li-Ion Cells + Single-Cell Holders** | 2 | ₹496 | Standalone battery power |
| 9 | **Yellow BO Gear Motor (Single Shaft)** + 3D-Printed Spindle Rig | 1 | ₹129 | Benchtop spindle test rig |
| 10 | **Passive Piezo Buzzer, 5 mm LEDs, Push-Button, `0.1 µF`/`100 µF` Caps, Custom PCB** | 1 set | ₹100 | HMI alerts, speed control & EMI suppression |
| | **Total Prototype BOM** | | **~₹2,670** | |

---

## 5. Build, Flash & Demo Instructions

### 5.1 Reproduce ML Dataset, Training & C++ Parity (Python 3.10+)

```bash
cd ml_pipeline
pip install numpy scipy pandas scikit-learn matplotlib
python generate_dataset.py       # 36 unseen-run 250 Hz runs + 90 OOD non-sync anomaly windows
python train_and_export.py       # OLS baselines + 30-Tree RF -> export/spindle_model.h
python verify_and_plot.py        # Verifies 100% Python <-> C++ parity & regenerates plots
```

### 5.2 Build & Flash ESP32-C3 Firmware (ESP-IDF v5.5)

1. Switch **battery power OFF** and connect the Glyph C3 via USB-C (e.g., `COM3`).
2. Run in an ESP-IDF v5.5 environment (`cmd.exe`):

```bat
cd firmware\spindle_monitor
idf.py set-target esp32c3
idf.py build
idf.py -p COM3 flash
```

### 5.3 Standalone Operation & Live Demo Controls

- **Auto-Start Standalone:** Unplug USB-C and switch battery ON. The spindle auto-starts at `LOW` (`PWM 110`), loads the calibrated baseline from NVS flash (or auto-calibrates on first boot in ~6 s), and updates the OLED every ~2 seconds.
- **Physical `RX` Button (`GPIO 20`):**
  - **Short press:** Steps speed **`LOW (110) → MID (150) → HIGH (195) → LOW (110)`** with a brief piezo chirp.
  - **Long press (hold ~2 s):** Captures 3 healthy windows (~6 s) and commits a fresh baseline to NVS flash.
- **Triggering Live Faults (~4–5 s via 2-of-3 voter):**
  - **Zero-False-Alarm Demo:** Tap the rig once (~1 s) → stays **`NORMAL`**.
  - **Imbalance:** Tape a small nut/bolt/coin to one edge of the disc → OLED flags fault + Red LED + `2.7 kHz` buzzer.
  - **Looseness / Non-Sync Impact:** Gently hold a plastic pen/cardboard strip steadily against the disc edge for ~5 s (or loosen the mount screw).
- **Optional USB Serial Commands (`115200` baud):** `0` Stop | `1`/`2`/`3` Low/Mid/High | `w` Auto-sweep | `c` Calibrate | `r` Reset baseline | `l` CSV logger | `t` **5-case On-Chip Self-Test (`5/5 PASS`)**.

---

## 6. CraftifAI FirmGen Deliverables

- **Exported FirmGen Chat History (71 messages):** [firmgen/chat-c65bbe4e-88cc-4200-a88f-6a4a56e79fb1.html](./firmgen/chat-c65bbe4e-88cc-4200-a88f-6a4a56e79fb1.html)
- **Uploaded Hardware & Firmware Context Specs:** [firmgen/upload_context/](./firmgen/upload_context/) (`pins.h`, `01_HARDWARE_PINMAP.md`, `02_FIRMWARE_SPEC.md`, `03_FIRMGEN_PROMPT.txt`)

### FirmGen Task List & Iteration History Screenshots

| 1. Generated 19-Step Task List & Coding Phase | 2. ESP-IDF Architecture Adaptation |
|---|---|
| ![FirmGen Task List](./firmgen/screenshots/01_firmgen_task_list.jpg) | ![FirmGen ESP-IDF Plan](./firmgen/screenshots/02_firmgen_esp_idf_plan.png) |

| 3. ESP32-C3 Build & Syntax Validation | 4. Hardware Bus & Sensor Debug Trace |
|---|---|
| ![FirmGen Build Validation](./firmgen/screenshots/03_firmgen_build_validation.jpg) | ![FirmGen Hardware Debug Trace](./firmgen/screenshots/04_firmgen_hardware_debug_trace.jpg) |

---

## 7. 3D / CAD Enclosure & Spindle Rig Files

- **Spindle Rotor / Disc Assembly:** [cad/spindlefinal.stp](./cad/spindlefinal.stp) (`STEP`) | [cad/spindlefinal.stl](./cad/spindlefinal.stl) (`STL`)
- **Sensor & Controller Housing:** [cad/housingfinal.stp](./cad/housingfinal.stp) (`STEP`) | [cad/housingfinal.stl](./cad/housingfinal.stl) (`STL`)
- **All CAD files folder:** [cad/](./cad/)

---

## 8. Current Limitations & Future Work

1. **Benchtop BO Motor vs. Industrial High-Speed Spindle:** Our prototype uses a `60–320 RPM` single-shaft yellow BO plastic gear motor rather than a `10,000–24,000 RPM` steel-bearing CNC spindle. Consequently, sampling runs at **`250 Hz`** (`125 Hz` Nyquist) over I2C rather than `10–50 kHz` industrial SPI/IEPE accelerometers, and a rolling-element bearing degradation class was intentionally excluded (since the BO rig has no rolling bearings—though the `40–115 Hz` non-synchronous band and `CAUSE UNKNOWN` stage extend directly to BPFO/BPFI bearing frequencies on higher-rate hardware).
2. **Synthetic Training + On-Device Adaptation:** The base 30-tree Random Forest is trained on physics-informed synthetic time-domain waveforms and adapted to the physical BO motor via on-device NVS baseline calibration (`sigma_scale = 4.5` to absorb plastic gearbox scatter). Collecting a multi-rig real-hardware labeled dataset will tighten fault sensitivity further.
3. **Brushed-Motor Commutator EMI:** Unshielded brushed DC motor arcing can disturb I2C and induce spurious IR edges. Mitigated in firmware via **Synchronous Zero-Current Motor Blanking**, majority-voted software I2C, and bounded HPS FFT RPM fallback, and in hardware via `0.1 µF` ceramic + `100 µF` decoupling caps. Industrial brushless/VFD spindles or shielded twisted-pair cabling eliminate this naturally.
4. **Deferred Optional Channels (`ACS712` & Condenser Mic):** The unamplified condenser mic was pruned due to ambient hall noise, and `ACS712` (`GPIO 0`, `HAS_ACS712 = false`) is unpopulated on `Team_20.zip` PCB (firmware keeps drop-in hooks for `NORMAL (LOAD)` discrimination).
5. **Thermal Contact & Industrial Packaging:** `DS18B20` requires an external `4.7 kΩ` pull-up on `GPIO 1` and falls back cleanly to `28.0 °C` when unplugged; shop-floor deployment should bond the probe directly to the spindle bearing housing inside an IP-rated dust/coolant-sealed housing.

---

## 9. Demo Video & Project Photos

- **Demo Video (1–2 min Walkthrough):** *[Paste YouTube / Google Drive link here]*
- **Hardware, Progress & Team Group Photos:** Upload 4–6 photos (including team group photo) into [media/photos/](./media/photos/) and embed them below:

```markdown
<!-- Uncomment after uploading photos to media/photos/ -->
<!-- ![Complete Prototype](./media/photos/01_prototype.jpg) -->
<!-- ![PCB & Wiring Close-up](./media/photos/02_pcb_wiring.jpg) -->
<!-- ![OLED Live Diagnostics](./media/photos/03_oled_live.jpg) -->
<!-- ![Team 20 Group Photo](./media/photos/04_team_group.jpg) -->
```
