#ifndef BOARD_H
#define BOARD_H

#include <stdbool.h>
#include <stdint.h>
#include "app_config.h"

/* Team_20.zip PCB wiring (Glyph C3 / ESP32-C3) */
#define BOARD_I2C_SDA_GPIO        APP_I2C_SDA_GPIO
#define BOARD_I2C_SCL_GPIO        APP_I2C_SCL_GPIO
#define BOARD_MOTOR_PWM_GPIO      APP_MOTOR_PWMA_GPIO
#define BOARD_MOTOR_FORWARD_GPIO  APP_MOTOR_AIN1_GPIO
#define BOARD_TEMP_GPIO           APP_TEMP_GPIO
#define BOARD_BUZZER_GPIO         APP_BUZZER_GPIO
#define BOARD_HALL_GPIO           APP_IR_TACH_GPIO
#define BOARD_GREEN_GPIO          APP_LED_GREEN_GPIO
#define BOARD_RED_GPIO            APP_LED_RED_GPIO

#define BOARD_LED_ACTIVE_LEVEL    (APP_LEDS_ACTIVE_LOW ? 0 : 1)
#define BOARD_LED_INACTIVE_LEVEL  (APP_LEDS_ACTIVE_LOW ? 1 : 0)
#define BOARD_MOTOR_FORWARD_LEVEL 1

#ifndef BOARD_NAME
#define BOARD_NAME "glyph_c3_team20"
#endif

const char *board_name(void);

#endif /* BOARD_H */
