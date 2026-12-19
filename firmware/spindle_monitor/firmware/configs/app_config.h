/** @file app_config.h
 * Glyph C3 application configuration — Team_20.zip PCB (synced to pins.h).
 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* Pin mapping — Team_20.zip PCB (PIN_* constexprs live in pins.h) */
#define APP_I2C_SDA_GPIO        4
#define APP_I2C_SCL_GPIO        5
#define APP_MOTOR_PWMA_GPIO     2
#define APP_MOTOR_AIN1_GPIO     3
#define APP_TEMP_GPIO           1
#define APP_BUZZER_GPIO         10
#define APP_IR_TACH_GPIO        6
#define APP_LED_GREEN_GPIO      8
#define APP_LED_RED_GPIO        9
#define APP_ACS712_GPIO         0

/* Polarity & Optional Sensors (Team_20.zip) */
#define APP_LEDS_ACTIVE_LOW     0      /* false = Active-HIGH; set 1 only if R1/R2 reworked to +3.3V */
#define APP_HAS_ACS712          0      /* false = not populated on Team_20.zip PCB */
#define APP_IR_MARKS_PER_REV    1U
#define APP_IR_DEBOUNCE_US      30000LL /* 30 ms ISR debounce lockout */

/* Isolated LEDC Timers: Motor = Timer 0 / Ch 0 (20 kHz), Buzzer = Timer 1 / Ch 2 (2.7 kHz) */
#define APP_MOTOR_LEDC_CH       0
#define APP_PWM_HZ              20000U
#define APP_BUZZER_LEDC_CH      2
#define APP_BUZZER_FREQ_HZ      2700U
#define APP_BUZZER_DUTY         128U   /* 50% of 8-bit */

/* Sampling, I2C & Diagnostic Tuning */
#define APP_SAMPLE_COUNT        512U
#define APP_SAMPLE_PERIOD_US    4000U
#define APP_I2C_HZ              100000U /* 100 kHz for jumper-wire reliability */
#define APP_MPU_ADDRESS         0x68U
#define APP_OLED_ADDRESS        0x3CU
#define APP_ALARM_PULSE_MS      220U
#define APP_CAL_WINDOWS         3U     /* Fast ~6s live baseline calibration for demo */
#define APP_SWEEP_WINDOWS       4U
#define APP_TEMP_CONVERSION_US  187500LL
#define APP_TEMP_STALE_US       6000000LL
#define APP_TEMP_FALLBACK_C     28.0f
#define APP_SAMPLE_MAX_LATENESS_US 1500LL
#define APP_I2C_TIMEOUT_MS      30
/* Tuned for 7.4-8.4V 2x18650 pack with synchronous quiet-window blanking (~64% drive duty) */
#define APP_PWM_LOW             110U
#define APP_PWM_MID             150U
#define APP_PWM_HIGH            195U

#endif
