# Spindle Condition Diagnostic Tool (`Team_20`)

> **Hardware Hackathon 4.0 — Problem Statement 04: Spindle Condition Diagnostics**  
> We built a low-cost, clamp-on, standalone diagnostic tool that tells a machine shop whether a spindle is healthy, which fault is developing, and how urgently to act. Mounted on the spindle housing, it combines **vibration (`MPU-6050`)**, **rotational speed (`IR tachometer` + HPS FFT fallback)**, and **temperature (`DS18B20`)** on a **PCB Cupid Glyph C3 (`ESP32-C3`)**, with an on-device **Dual Butterworth DSP + 30-Tree Random Forest** turning sensor waveforms into a plain-English verdict in **`~0.29 ms`** — with **zero cloud or laptop dependency**.

---

## Quick Navigation (Submission Deliverables)

| Deliverable | Repository Location | Status |
|---|---|---|
| **Full Architecture & DSP Math** | [ARCHITECTURE.md](./ARCHITECTURE.md) | Included |
| **ESP-IDF Firmware (ESP32-C3)** | [firmware/spindle_monitor/](./firmware/spindle_monitor/) & [spindle_model.h](./firmware/sources/spindle_model.h) | Included (Flashed & Verified) |
| **ML Pipeline & Jupyter Notebook** | [ml_pipeline/](./ml_pipeline/) ([spindle_ml_pipeline.ipynb](./ml_pipeline/spindle_ml_pipeline.ipynb)) | Included |
| **CraftifAI FirmGen Chat Export** | [firmgen/chat-c65bbe4e-88cc-4200-a88f-6a4a56e79fb1.html](./firmgen/chat-c65bbe4e-88cc-4200-a88f-6a4a56e79fb1.html) | Included (71 messages) |
| **FirmGen Task List & Iteration Screenshots** | [firmgen/screenshots/](./firmgen/screenshots/) | Included (4 screenshots) |
| **PCB Design Files & Gerbers** | [pcb/Team_20.zip](./pcb/Team_20.zip), [pcb/gerbers/](./pcb/gerbers/), [Schematic PDF](./pcb/spindle_controller_schematic_and_connections.pdf) | Included (Gerbers + Drill + Schematics) |
| **3D / CAD Enclosure & Spindle Rig** | [cad/spindlefinal.stp](./cad/spindlefinal.stp), [cad/housingfinal.stp](./cad/housingfinal.stp) (+ `.stl`) | Included (`.STP` + `.STL`) |
| **Hardware & Team Photos** | [media/photos/](./media/photos/) | 4 prototype photos included *(add team group photo)* |
| **Demo Video (1–2 min)** | *[Insert YouTube / Drive Demo Video URL Here](#10-demo-video--project-photos)* | *Add recorded video link* |

---

## 1. Problem Statement

Small and mid-sized machining shops run their CNC spindles until something breaks, or service them on a fixed calendar, because continuous condition monitoring is too expensive and requires a vibration specialist to interpret. Conventional fixed-threshold vibration meters also generate frequent **false alarms whenever spindle speeds or operating loads change**.

Shops need an affordable, portable, contact-type diagnostic tool that mounts on the spindle housing, measures vibration, rotational speed, and temperature together, and uses on-device machine learning to report spindle condition in plain terms: **whether it is healthy, which fault is developing (`imbalance`, `looseness`, `non-synchronous anomaly`, `overheating`), and how urgently to intervene.**

- **In scope:** Real-time condition diagnosis of a running spindle on machines that have no built-in condition monitoring, with speed-adaptive normalization and standalone visual/audible alerts.
- **Out of scope (for now):** Cutting-tool wear and surface cut quality, remaining-useful-life (RUL) prediction, and direct integration into the machine's proprietary CNC controller.

---

## 2. Pain Points We Address

The core pain is **unplanned spindle downtime** that nobody saw coming. Our tool targets each reason developing faults go unseen today:

| Pain Point | What Happens Today | How Our Tool Addresses It |
|---|---|---|
| **Unplanned spindle failure** | A seized or damaged spindle stops the machine, scraps the part in progress, and requires a costly rebuild with a long lead time. | Tracks vibration and temperature continuously and flags a developing fault while it is still an early warning. |
| **Monitoring is too expensive** | Industrial condition-monitoring systems are priced per machine (`₹50,000+`) and are hard to justify for a small shop. | Built from accessible embedded parts (`ESP32-C3`, `MPU-6050`, `IR tachometer`, `DS18B20`, `OLED`) for **`~₹2,670`** prototype cost. |
| **Diagnosis needs an expert** | Reading FFT vibration spectra takes a trained vibration analyst most small shops do not have. | Dual Butterworth DSP + 30-Tree Random Forest turns raw waveforms into a plain verdict, `0–100%` Health Score, and action on the OLED, LEDs, and buzzer. |
| **Readings ignore spindle speed** | Handheld vibration meters give one fixed overall number, causing false alarms when RPM varies from job to job. | Tracks RPM via IR tachometer (with HPS FFT fallback) and normalizes vibration at running-speed orders (`1×, 2×, 3×, 4×`) plus a separate non-synchronous band (`40–115 Hz`). |
| **Calendar maintenance wastes or misses** | Fixed-interval servicing replaces healthy parts early and still misses faults that develop between visits. | Supports condition-based maintenance: act when the data and sustained fault alerts say so. |
| **Older machines have no sensors** | Legacy or closed-controller CNC/VMC machines cannot be monitored without invasive retrofits. | Clamp-on, battery-capable, and standalone: needs no wiring into the machine or its CNC controller. |

---

## 3. Target Users

The primary user is the **maintenance team at a small or mid-sized CNC machine shop**, while operators, managers, service providers, and training labs benefit from the same readings:

| User | What They Need | How They Use the Tool |
|---|---|---|
| **Maintenance technicians & engineers (primary)** | Early, trustworthy warning and a likely root cause before tearing down a spindle. | Clamp it onto a suspect spindle or leave it on critical machines; read fault class, anomaly score $D$, and RF vote confidence (`xx/30`). |
| **CNC machine operators** | A simple go / caution / stop signal during a shift without decoding graphs. | Glance at the OLED Health %, Green/Red status LEDs, and `2.7 kHz` audible buzzer alarm. |
| **Production & plant managers** | Fewer surprise stoppages and planned maintenance windows. | Use logged CSV health scores and anomaly trends to schedule servicing between jobs. |
| **Spindle repair & service providers** | A quick, portable health check before and after a spindle rebuild. | Run it as a pre/post-rebuild acceptance test and attach logged metrics to the service report. |
| **Technical institutes & training labs** | An affordable, hands-on way to teach predictive maintenance & DSP. | Demonstrate live fault signatures (`imbalance`, `looseness`, `non-sync rubbing`) and run the built-in 5-case on-chip self-test (`t`). |

---

## 4. How the Tool Works & Verified Benchmarks

The tool runs a strictly sequential **four-stage real-time pipeline** every ~2 seconds (`512` samples @ `250 Hz`), **100% on the ESP32-C3**:

1. **Sense:** The `MPU-6050` on the spindle housing measures 2-axis (`X/Y`, `±8 g`) vibration at `250 Hz` using **Synchronous Zero-Current Motor Blanking** (briefly coasting the TB6612FNG to `0 mA` during I2C reads to eliminate brushed-motor EMI). The `IR tachometer` (`GPIO 6`, `30 ms` ISR debounce + HPS FFT fallback) measures RPM, and `DS18B20` (`GPIO 1`) reads housing surface temperature asynchronously.
2. **Extract Features:** Dual 2nd-order Butterworth IIR Band-Pass filters split raw vibration into the **Synchronous Band (`1.5–38 Hz`)** and **Non-Synchronous High-Frequency Band (`40–115 Hz`)**. A 512-point Hann `float32` FFT extracts **10 physics-informed features** (`vib_rms`, `1×`, `2×`, `3×+4×`, harmonic ratio, non-sync energy ratio, `HF RMS`, `HF kurtosis`, `HF crest factor`, and nominal/optional current), normalized against a **6-second on-device calibrated baseline** stored in NVS flash.
3. **Classify (Two-Stage Edge AI):**
   - **Stage 1 — Weighted Anomaly Gate:** Computes anomaly score $D$ and continuous **`0–100%` Health Score**; catches unexpected rubbing, chatter, or impacts honestly as **`CAUSE UNKNOWN` (`Non-sync anomaly!`)** instead of guessing.
   - **Stage 2 — 30-Tree Random Forest (`~0.29 ms`):** Classifies `NORMAL`, `IMBALANCE`, or `LOOSENESS` with an **`18/30` vote quorum** plus a **`2-of-3` persistence voter (~4 s)** so accidental 1-second table bumps never trigger false alarms.
4. **Report:** Displays `HP%`, `RPM`, `Temp`, verdict, operator action, $D$, and `RF votes/30` on the `0.96"` OLED, drives Green/Red LEDs + `2.7 kHz` piezo buzzer, and streams structured telemetry / CSV lines over USB Serial (`115200` baud) for logging and retraining.

### Verified Performance Summary

| Metric | Conventional Fixed RMS | **Our DSP + 2-Stage Edge AI (ESP32-C3)** |
|---|---|---|
| High-RPM Healthy False Alarm Rate (`≥ 260 RPM`) | **100.0%** | **0.00%** |
| Fault Recall (`IMBALANCE` / `LOOSENESS`) | — | **100.0% / 100.0%** (unseen runs) |
| Unseen Non-Sync Rubbing/Impact → `CAUSE UNKNOWN` | N/A | **100.0%** (`90/90`, mean $D = 13.88$) |
| On-Chip Bare-Board Self-Test (`'t'`) | — | **5 / 5 PASSED** (`30/30` tree votes) |
| Python ↔ C++ Parity (`float32` Biquads & 30 Trees) | — | **100% exact** (`5.6e-6` max filter error) |
| Live Calibrated Hardware Rig (`LOW/MID/HIGH`) | — | **`NORMAL`, `HP: 96–100%`, `D: 0.23–1.29`, `RF: 29–30/30`** |
| Measured On-Chip Latency & Binary Size | — | **DSP `~173 ms`**, **ML `~0.29 ms` (`290 µs`)**, `276 KB` (`91%` flash free) |

![DSP Synchronous vs Non-Synchronous Segregation](./ml_pipeline/results/dsp_segregation_demo.png)

---

## 5. Hardware Wiring, PCB & Bill of Materials (BOM)

### 5.1 Pin Mapping (`Team_20.zip` Custom PCB — PCB Cupid Glyph C3 / ESP32-C3)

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

### 5.2 PCB, Gerber & Schematic Links

- **Manufacturing Gerber Archive (`Team_20.zip`):** [pcb/Team_20.zip](./pcb/Team_20.zip)
- **Extracted KiCad Gerbers & Drill Files (11 files):** [pcb/gerbers/](./pcb/gerbers/) (`F_Cu.gtl`, `B_Cu.gbl`, `F_Mask.gts`, `B_Mask.gbs`, `F_Paste.gtp`, `B_Paste.gbp`, `F_Silkscreen.gto`, `B_Silkscreen.gbo`, `Edge_Cuts.gm1`, `job.gbrjob`, `new_pcb_again.drl`)
- **Schematic & Connections PDF:** [pcb/spindle_controller_schematic_and_connections.pdf](./pcb/spindle_controller_schematic_and_connections.pdf)
- **KiCad Schematic (`new pcb again.kicad_sch`):** [pcb/kicad_schematic_team20.jpg](./pcb/kicad_schematic_team20.jpg)
- **System Block & Wiring Diagram:** [pcb/system_wiring_diagram.jpg](./pcb/system_wiring_diagram.jpg)

<p align="center">
  <img src="./pcb/kicad_schematic_team20.jpg" alt="Team_20 KiCad Schematic" width="760"/>
</p>

### 5.3 Bill of Materials (BOM)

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

## 6. Build, Flash & Demo Instructions

### 6.1 Reproduce ML Dataset, Training & C++ Parity (Python 3.10+)

```bash
cd ml_pipeline
pip install numpy scipy pandas scikit-learn matplotlib
python generate_dataset.py       # 36 unseen-run 250 Hz runs + 90 OOD non-sync anomaly windows
python train_and_export.py       # OLS baselines + 30-Tree RF -> export/spindle_model.h
python verify_and_plot.py        # Verifies 100% Python <-> C++ parity & regenerates plots
```

### 6.2 Build & Flash ESP32-C3 Firmware (ESP-IDF v5.5)

1. Switch **battery power OFF** and connect the Glyph C3 via USB-C (e.g., `COM3`).
2. Run in an ESP-IDF v5.5 environment (`cmd.exe`):

```bat
cd firmware\spindle_monitor
idf.py set-target esp32c3
idf.py build
idf.py -p COM3 flash
```

### 6.3 Standalone Operation & Live Demo Controls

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

## 7. CraftifAI FirmGen Deliverables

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

## 8. 3D / CAD Enclosure & Spindle Rig Files

- **Spindle Rotor / Disc Assembly:** [cad/spindlefinal.stp](./cad/spindlefinal.stp) (`STEP`) | [cad/spindlefinal.stl](./cad/spindlefinal.stl) (`STL`)
- **Sensor & Controller Housing:** [cad/housingfinal.stp](./cad/housingfinal.stp) (`STEP`) | [cad/housingfinal.stl](./cad/housingfinal.stl) (`STL`)
- **All CAD files folder:** [cad/](./cad/)

---

## 9. Current Limitations & Next Steps

The biggest gaps between our working hackathon prototype and a shop-floor industrial product are **accelerometer bandwidth**, **benchtop test-rig dynamics vs. high-speed steel-bearing spindles**, and **real labeled industrial fault data**:

| Area | Current Limitation | Why It Matters |
|---|---|---|
| **Vibration sensor bandwidth** | The `MPU-6050` is sampled at `250 Hz` (`125 Hz` Nyquist, `±8 g`, 2-axis X/Y) over I2C, with an internal ceiling around `1 kHz` (`~260 Hz` usable bandwidth). | Well suited for our `150–320 RPM` benchtop rig, but early rolling-element bearing defects on `10,000–24,000 RPM` CNC spindles appear in the multi-kHz range and would be missed. |
| **Test rig vs. real CNC spindle** | Validated on a single-shaft yellow BO plastic gear motor rig without rolling-element bearings (`sigma_scale = 4.5` absorbs plastic gearbox scatter). | A dedicated rolling-element bearing-wear class was intentionally excluded on this rig; real steel spindles exhibit cleaner synchronous orders and higher-frequency bearing resonances. |
| **Mounting sensitivity** | Vibration readings depend on how firmly and where the sensor housing is mounted. | A loose clamp can mimic mechanical looseness, and moving the tool to a new surface requires a quick 6-second re-calibration (`RX` button hold). |
| **Speed sensing & EMI** | The optical IR tachometer needs a reflective mark and clear line of sight; brushed-motor commutator arcs can inject EMI onto I2C/IR lines. | Coolant, chips, or ambient light can disrupt optical pulses (mitigated via `30 ms` ISR debounce, HPS FFT fallback, Synchronous Zero-Current Motor Blanking, and `0.1 µF`/`100 µF` decoupling caps). |
| **Temperature measurement** | `DS18B20` reads external housing temperature (not the internal bearing race), needs a `4.7 kΩ` pull-up on `GPIO 1`, and defaults gracefully to `28.0 °C` if disconnected. | External thermal readings lag internal bearing heating and are affected by ambient air and coolant. |
| **ML training data** | The base 30-tree Random Forest is trained on physics-informed synthetic time-domain data and adapted to the physical rig via on-device NVS baseline calibration. | Real labeled fault datasets recorded across multiple industrial spindles are still needed to validate fleet-wide false-alarm rates. |
| **Operating load sensing** | Optional `ACS712` current sensor (`GPIO 0`, `HAS_ACS712 = false`) is not populated on the `Team_20.zip` PCB (unamplified mic was also pruned due to ambient hall noise). | Heavy cutting loads without current feedback can raise vibration similarly to a fault; firmware keeps `HAS_ACS712` hooks ready for drop-in use. |
| **Diagnosis scope & enclosure** | Detects single dominant faults (`IMBALANCE`, `LOOSENESS`) and unknown non-synchronous anomalies (`CAUSE UNKNOWN`), with no remaining-useful-life (RUL) estimate or IP-rated enclosure yet. | Combined simultaneous faults may be flagged generically, and a PLA prototype housing is not yet sealed against CNC coolant and metal swarf. |

### Next Steps
The fastest path to close these gaps is to **record labeled fault runs directly on a real CNC spindle** (using the built-in `'l'` CSV serial logger) and retrain our Python pipeline (`train_and_export.py --csv ...`) into a drop-in `spindle_model.h`. Beyond data, the key hardware upgrades are a **wider-band SPI/IEPE accelerometer** (such as `ADXL1002` / `IIS3DWB`) to capture multi-kHz early bearing defects, enabling the **current clamp / `ACS712`** channel for cutting-load compensation, and packaging the PCB inside a **coolant-resistant IP65 aluminum clamp-on enclosure** with optional Wi-Fi/MQTT fleet logging.

---

## 10. Demo Video & Project Photos

- **Demo Video (1–2 min Walkthrough):** *[Paste YouTube / Google Drive link here]*

### Hardware Prototype & Live Diagnostics Gallery ([media/photos/](./media/photos/))

| 1. Full Benchtop Spindle Test Rig & Sensor Mount | 2. 3D-Printed Motor Housing & IR Tachometer Close-Up |
|---|---|
| ![Full Spindle Rig](./media/photos/01_spindle_rig_full.jpg) | ![Spindle Head & IR Sensor](./media/photos/02_spindle_head_closeup.jpg) |

| 3. Live OLED — Healthy Running (`NORMAL`, `SPD:MID`) | 4. Live OLED — Stage 1 Fault (`NON-SYNC ANOMALY!`) |
|---|---|
| ![OLED Normal Live](./media/photos/03_oled_normal_live.jpg) | ![OLED Non-Sync Anomaly](./media/photos/04_oled_nonsync_anomaly.jpg) |

*(Add your team group photo to `media/photos/` before final lock!)*
