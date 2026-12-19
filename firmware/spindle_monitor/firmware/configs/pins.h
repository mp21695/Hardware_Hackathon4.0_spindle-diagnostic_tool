#pragma once
// ============================================================================
// Hardware Pin Map — Team_20.zip PCB (PCB Cupid Glyph C3 / ESP32-C3)
// ============================================================================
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
// Set to true ONLY if R1/R2 top pads were reworked to +3.3V;
// Set to false if D3/D4 were soldered flipped 180° with R1/R2 on GND.
static constexpr bool LEDS_ACTIVE_LOW = false;

// Optional External ACS712 Current Sensor (not populated on Team_20.zip PCB)
static constexpr bool HAS_ACS712     = false;
static constexpr int  PIN_ACS712     = 0;   // U1.5 / U1.20 (ADC1_CH0)

// Demo Speed / Calibration Push-Button (wired RX -> button -> GND, INPUT_PULLUP)
static constexpr int  PIN_SPEED_BTN  = 20;  // U1.14 (uRx / GPIO 20)
