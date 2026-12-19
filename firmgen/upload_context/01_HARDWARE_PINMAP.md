# Hardware Context & Pinout Map — Team_20.zip PCB (For CraftifAI FirmGen)

## 1. Target Microcontroller & Board
- **Board:** PCB Cupid Glyph C3 (`GD001-Glyph-C3`) on **`Team_20.zip` PCB**
- **MCU:** Espressif **ESP32-C3-MINI-1-N4** (Single-core 32-bit RISC-V @ 160 MHz, 400 KB SRAM, 4 MB Flash, NO hardware FPU)
- **Framework:** ESP-IDF (C++ `main.cpp` directly `#include`-ing `"pins.h"` and `"spindle_model.h"` verbatim!)

## 2. Component-by-Component PCB Wiring (`Team_20.zip`)
- **J1 (Power Input, 2-pin, 1.0 mm):** `Pin 1 [sq] = GND`, `Pin 2 = +VIN` → `U2.VM` + `U5.IN`.
- **U5 (GM015 DC-DC Buck):** `Right-Bottom [sq] = IN (+VIN)`, `Right-Top = GND`, `Left-Bottom = GND`, `Left-Top [sq] = 5V OUT` → `U1.19 (VBUS)`. *(Verify 5.0 V first; NEVER connect USB-C while J1 battery power is connected!)*
- **U2 (GM010-TB6612FNG Motor Driver):**
  - Control: `Right #1 [sq] (PWMA) → GPIO 2`, `Right #2 (AIN2) → GND`, `Right #3 (AIN1) → GPIO 3`, Right #4–#6 = NC.
  - Power: `Top-Left (VCC) → +3.3V`, `Top-Middle (GND) → GND`, `Top-Right [sq] (STBY) → +3.3V`, `Bottom-Right (VM) → +VIN`, Bottom-Left = NC.
  - Motor Out: `Left #1 [sq] (AO1) → J5.1`, `Left #2 (AO2) → J4.1`, Left #3–#6 = NC.
- **J3 (MPU-6050 / GY-521, 8-pin, 1.0 mm):** `Pin 8 = +3.3V`, `Pin 7 = GND`, `Pin 6 = SCL (GPIO 5)`, `Pin 5 = SDA (GPIO 4)`, Pins 1–4 = NC.
- **U3 (0.96" I2C OLED 128×64, 4-pin, 2.54 mm):** `Pin 1 [sq] = GND`, `Pin 2 = +3.3V`, `Pin 3 = SCL (GPIO 5)`, `Pin 4 = SDA (GPIO 4)` (`0x3C`).
- **U4 (DS18B20, TO-92, 1.27 mm):** `Pin 1 [sq] = GND`, `Pin 2 = DQ → GPIO 1`, `Pin 3 = +3.3V` + **external `4.7 kΩ` pull-up between Pin 2 & Pin 3**.
- **J2 (IR Tachometer, 3-pin, 1.0 mm):** `Pin 1 [sq] = GND`, `Pin 2 = +3.3V`, `Pin 3 = OUT` (**bodge wire: cut from `U1.21 GPIO 1`, jumped to `U1.12 GPIO 6`**).
- **BZ1 (Passive Piezo Buzzer):** `Bottom [+ sq] → GPIO 10`, `Top [-] → GND`.
- **D3 + R1 / D4 + R2 (Status LEDs):** `GPIO 8 → D3 [sq] → D3 (round) → R1 → GND` and `GPIO 9 → D4 [sq] → D4 (round) → R2 → GND`.

## 3. Authoritative Firmware Pin Header (`pins.h` — Include Directly!)
```cpp
#pragma once
#include <stdint.h>

// I2C Bus (MPU-6050 @ 0x68 + OLED @ 0x3C)
static constexpr int PIN_I2C_SDA     = 4;   // U1.27 -> J3.5 & U3.4
static constexpr int PIN_I2C_SCL     = 5;   // U1.28 -> J3.6 & U3.3
static constexpr uint32_t I2C_HZ     = 100000;

// TB6612FNG Motor Driver (U2: AIN2=GND, STBY=3.3V, AO1=J5, AO2=J4)
static constexpr int PIN_MOTOR_PWMA  = 2;   // U1.7  -> U2 PWMA (LEDC Ch 0, Timer 0)
static constexpr int PIN_MOTOR_AIN1  = 3;   // U1.8  -> U2 AIN1
static constexpr uint8_t  MOTOR_LEDC_CH   = 0;     // Timer 0
static constexpr uint32_t MOTOR_PWM_HZ    = 20000; // 20 kHz
static constexpr uint8_t  MOTOR_PWM_BITS  = 8;

// Passive Piezo Buzzer (BZ1) — MUST use Timer 1 (Ch 2), NOT Ch 1!
static constexpr int PIN_BUZZER      = 10;  // U1.11 -> BZ1 (+)
static constexpr uint8_t  BUZZER_LEDC_CH  = 2;     // Timer 1 (isolated from motor!)
static constexpr uint32_t BUZZER_FREQ_HZ  = 2700;  // 2.7 kHz, 50% duty = 128

// DS18B20 Temperature Sensor (U4) — add external 4.7k pull-up to 3.3V
static constexpr int PIN_DS18B20     = 1;   // U1.6  -> U4.2 (DQ)

// IR Tachometer (J2) — requires bodge wire: cut J2.3 from U1.21, jump to U1.12
static constexpr int PIN_IR_TACH     = 6;   // U1.12 -> J2.3 (OUT) [bodge from GPIO 1]
static constexpr uint32_t IR_DEBOUNCE_US = 30000UL; // 30 ms lockout

// Status LEDs (D3, D4)
static constexpr int PIN_LED_D3      = 8;   // U1.26 -> D3
static constexpr int PIN_LED_D4      = 9;   // U1.25 -> D4 (BOOT strapping pin!)
static constexpr bool LEDS_ACTIVE_LOW = false;

// Optional External ACS712 Current Sensor (not populated on Team_20.zip PCB)
static constexpr bool HAS_ACS712     = false;
static constexpr int  PIN_ACS712     = 0;   // U1.5 / U1.20 (ADC1_CH0)
```

## 4. Mandatory Peripheral & Timer Constraints
| Peripheral | Interface / Timer | Critical Firmware Rule |
|---|---|---|
| **MPU-6050 (`J3`)** | I2C (`GPIO 4/5`) @ **`100 kHz`** | Addr `0x68`; accept clone `WHO_AM_I` **`0x68, 0x70, 0x71, 0x98`**; `±8 g` (`4096 LSB/g`), DLPF `94 Hz` (`0x1A = 0x02`), sample at **`250 Hz`**. Auto-recover on transient NACK. |
| **0.96" SSD1306 (`U3`)** | I2C (`GPIO 4/5`) @ **`100 kHz`** | Addr `0x3C`, **`128×64` px**. Strictly sequential `Sample → DSP/ML → OLED` (NEVER redraw during 250 Hz sampling!). |
| **TB6612FNG (`U2`)** | **LEDC Timer 0, Ch 0** (`GPIO 2`) + `AIN1` (`GPIO 3`) | **`20 kHz`**, 8-bit (`0..255`). Presets: `STOP=0`, `LOW=140`, `MID=195`, `HIGH=250`. |
| **Passive Piezo (`BZ1`)** | **LEDC Timer 1, Ch 2** (`GPIO 10`) | **MUST use Timer 1 (`LEDC_TIMER_1`, Ch 2)** — NEVER Timer 0 / Ch 1 so `2.7 kHz` buzzer never overwrites `20 kHz` motor PWM! 50% duty = `128`, OFF = `0`. |
| **DS18B20 (`U4`)** | 1-Wire (`GPIO 1`, `4.7 kΩ` pull-up) | Non-blocking async reads! If missing/`nan`/`-127`, default gracefully to `28.0 °C` and retry periodically without blocking OLED or ML. |
| **IR Sensor (`J2`)** | GPIO ISR (`GPIO 6`, `INPUT_PULLUP`, `FALLING`) | **`IR_DEBOUNCE_US = 30000UL`** (`30 ms` lockout in ISR), `1` mark/rev. Auto-fallback to HPS FFT RPM if `< 2` pulses. |
| **LEDs (`D3`, `D4`)** | Digital (`GPIO 8`, `GPIO 9`) | Respect **`LEDS_ACTIVE_LOW`** (`false` = Active-HIGH: `ON = HIGH`, `OFF = LOW`). Initialize both OFF on boot! |
| **Optional ACS712** | `ADC1_CH0` (`GPIO 0`) | Guarded by **`if constexpr (HAS_ACS712)`** (default `false`). When `false`, supply nominal baseline `SpindleML::DEFAULT_SLOPE[9] * rpm + SpindleML::DEFAULT_INTERCEPT[9]` so `norm[9] == 1.0`. |
