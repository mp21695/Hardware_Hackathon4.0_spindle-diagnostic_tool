# Glyph C3 spindle monitor

ESP-IDF implementation, not Arduino. The original model is included directly from `sources/spindle_model.h` without edits. Model SHA256: F65260C6350038647660FE4D3A93E0109AF9DF166772F90E29778E07B838D04F.

## Hardware

GPIO4/5 shared 400 kHz I2C: MPU6050 0x68, SSD1306 0x3C. Motor PWM GPIO2, forward GPIO3; AIN2 grounded, STBY high. DS18B20 GPIO1 with external 4.7k pullup. Hall GPIO6 with two magnets/revolution. Active-high green/red GPIO7/20, buzzer GPIO10; active-low BOOT GPIO9. Native USB uses GPIO18/19; UART must not own GPIO20.

Disconnect battery before USB connection and verify buck output is 5.0 V. Check GPIO2 boot strapping with motor driver attached before powering the rig.

## Modules

`app/app.c` starts `services/spindle_service.cpp`, which owns phases, model, calibration and controls. `modules/spindle_dsp.cpp` computes specified features through the vendor-neutral `interfaces/spindle_io.h` seam. `platforms/esp32/spindle_io.cpp` owns all SDK calls, I2C, USB, float FFT, RMT 1-Wire, LEDC and NVS. `configs/app_config.h` stores raw values; BSP records wiring and polarity.

Motor starts stopped. Commands 1/2/3 select duties 140/195/250, 0 stops, w toggles four-window speed sweep, c starts five healthy-window calibration, r resets baseline, l toggles CSV. Hold BOOT for two seconds for calibration. Calibration lasts at least 10.24 seconds plus processing. Single-speed calibration removes RPM adaptation; no sweep false-alarm guarantee is made. NVS failures are reported and unrelated data is not erased. Temperature is unknown until a completed CRC-checked conversion; stale temperature, missing MPU or overheat inhibit motion until an explicit speed command after recovery.

Sampling is 512 pairs at 250 Hz; no OLED, temperature or NVS operations belong inside sampling. Invalid windows do not advance model voting. ESP-DSP float FFT substitutes for ArduinoFFT; symmetric Hann and 2/512 scaling preserve the requested spectrum convention. DS18B20 conversion is issued directly over the public RMT 1-Wire API to avoid the component's blocking conversion helper.

## Build and evidence

Open `spindle_monitor` as ESP-IDF project targeting esp32c3. Use Build only or Build, flash & monitor. Framework components resolve from `main/idf_component.yml`; retain dependency lockfile. Source references outside the project folder must be retained when relocating the project.

Untouched scaffold compiled successfully. Application compilation, numerical equivalence, memory/timing acceptance and all board experiments are pending. No hardware behavior has been verified. Full IDF runtime RAM is not promised below 20 KB; DSP/display buffers and library scratch must be measured separately.

CSV rows: label=-1 (unknown), run_id=0, source=live, load=0, rpm, then f0..f9. These are not verified training labels. Nominal current is configured, not measured; current-based load detection cannot be demonstrated with the unpopulated sensor.
