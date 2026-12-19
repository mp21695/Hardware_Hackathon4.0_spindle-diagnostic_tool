/** @file spindle_io.cpp
 * ESP-IDF hardware adapters for Team_20.zip PCB (Glyph C3 / ESP32-C3).
 * - Isolated LEDC Timer 0 / Ch 0 (20 kHz motor) & Timer 1 / Ch 2 (2.7 kHz passive piezo)
 * - 100 kHz I2C shared between MPU-6050 (clone-safe WHO_AM_I) & 0.96" OLED (128x64)
 * - IR Tachometer ISR on GPIO 6 with 30 ms debounce lockout
 * - Polarity-aware LEDs D3 (GPIO 8) & D4 (GPIO 9) via LEDS_ACTIVE_LOW in pins.h
 * - Graceful non-blocking DS18B20 on GPIO 1 with automatic retry
 */
#include "spindle_io.h"
#include "app_config.h"
#include "pins.h"
#include "board.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/usb_serial_jtag.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "esp_log.h"
#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "dsps_fft2r.h"

namespace {
constexpr int kSamples = 512;
constexpr int kBins = 256;
constexpr float kPi = 3.14159265358979323846f;
constexpr uint32_t kRecordVersion = 2U;
constexpr uint32_t kModelIdentity = 0x3C1A5501U; /* 3-class Team_20 model */
constexpr uint8_t kSkipRom = 0xCC;
constexpr uint8_t kConvert = 0x44;
constexpr uint8_t kReadPower = 0xB4;

static esp_timer_handle_t wake_timer;
static TaskHandle_t owner;
static portMUX_TYPE ir_lock = portMUX_INITIALIZER_UNLOCKED;
static uint32_t pulses;
static int64_t first_ir_edge_us, last_ir_edge_us;
static bool counting;
static bool display_ready, nvs_ready;
static uint8_t motor_active_duty;
static float last_temperature = NAN;
static int64_t temperature_at, conversion_at, last_temp_retry_at;
static bool conversion_pending;
static float fft_table[kSamples], fft_data[2 * kSamples];

struct BaselineRecord {
    uint32_t version;
    uint32_t model;
    uint32_t count;
    float values[10];
    uint32_t checksum;
};

static uint32_t record_checksum(const BaselineRecord &record)
{
    const uint8_t *bytes = reinterpret_cast<const uint8_t *>(&record);
    uint32_t hash = 2166136261U;
    for (size_t i = 0; i < offsetof(BaselineRecord, checksum); ++i) {
        hash = (hash ^ bytes[i]) * 16777619U;
    }
    return hash;
}

static void timer_wake(void *)
{
    xTaskNotifyGive(owner);
}

/* IR Tachometer falling-edge ISR with 30 ms debounce lockout (prevents LM393 chatter). */
static void IRAM_ATTR ir_edge(void *)
{
    const int64_t now = esp_timer_get_time();
    portENTER_CRITICAL_ISR(&ir_lock);
    if (counting && (pulses == 0 || (now - last_ir_edge_us >= static_cast<int64_t>(IR_DEBOUNCE_US)))) {
        if (pulses == 0) { first_ir_edge_us = now; }
        last_ir_edge_us = now;
        ++pulses;
    }
    portEXIT_CRITICAL_ISR(&ir_lock);
}

static bool check(esp_err_t error, const char *operation)
{
    if (error != ESP_OK) {
        ESP_LOGE("spindle_io", "%s: %s", operation, esp_err_to_name(error));
        return false;
    }
    return true;
}

/* ============================================================================
 * EMI-Hardened Software Open-Drain I2C (GPIO 4 SDA, GPIO 5 SCL)
 * Replaces ESP-IDF esp_driver_i2c to eliminate the ESP32-C3 i2c_ll_is_bus_busy()
 * infinite spinlock hang under brushed DC motor EMI, while adding 3-sample
 * majority voting on SDA and instant 9-clock bus recovery.
 * ============================================================================ */
static constexpr gpio_num_t kSda = static_cast<gpio_num_t>(PIN_I2C_SDA);
static constexpr gpio_num_t kScl = static_cast<gpio_num_t>(PIN_I2C_SCL);
static constexpr uint32_t kI2cDelayUs = 8; /* ~55 kHz: clean RC rise & ~1.3ms 6-byte MPU read */
static uint8_t mpu_addr = APP_MPU_ADDRESS;

/* Synchronous Zero-Current Motor Blanking:
 * Sets TB6612FNG AIN1=0 (with AIN2=GND -> High-Z Coast, I_motor = 0 mA)
 * during I2C transactions so brushed-motor commutator arcing is 0 during I2C! */
struct MotorQuietGuard {
    bool blanked = false;
    MotorQuietGuard() {
        if (motor_active_duty != 0) {
            gpio_set_level(static_cast<gpio_num_t>(PIN_MOTOR_AIN1), 0);
            esp_rom_delay_us(350);
            blanked = true;
        }
    }
    ~MotorQuietGuard() {
        if (blanked && motor_active_duty != 0) {
            gpio_set_level(static_cast<gpio_num_t>(PIN_MOTOR_AIN1), BOARD_MOTOR_FORWARD_LEVEL);
        }
    }
};

static inline void bb_sda_low(void) { gpio_set_level(kSda, 0); }
static inline void bb_sda_rel(void) { gpio_set_level(kSda, 1); }
static inline void bb_scl_low(void) { gpio_set_level(kScl, 0); }
static inline void bb_scl_rel(void)
{
    gpio_set_level(kScl, 1);
    for (int t = 0; t < 40 && gpio_get_level(kScl) == 0; ++t) { esp_rom_delay_us(1); }
}

static inline bool bb_sda_vote(void)
{
    int sum = gpio_get_level(kSda);
    esp_rom_delay_us(1);
    sum += gpio_get_level(kSda);
    esp_rom_delay_us(1);
    sum += gpio_get_level(kSda);
    return sum >= 2;
}

static void bb_i2c_stop(void)
{
    bb_sda_low();
    esp_rom_delay_us(kI2cDelayUs);
    bb_scl_rel();
    esp_rom_delay_us(kI2cDelayUs);
    bb_sda_rel();
    esp_rom_delay_us(kI2cDelayUs);
}

static void bb_i2c_recover(void)
{
    bb_sda_rel();
    esp_rom_delay_us(kI2cDelayUs);
    for (int i = 0; i < 9; ++i) {
        bb_scl_low();
        esp_rom_delay_us(kI2cDelayUs);
        bb_scl_rel();
        esp_rom_delay_us(kI2cDelayUs);
    }
    bb_i2c_stop();
}

static void bb_i2c_init(void)
{
    gpio_reset_pin(kSda);
    gpio_reset_pin(kScl);
    gpio_config_t cfg = {};
    cfg.pin_bit_mask = (1ULL << PIN_I2C_SDA) | (1ULL << PIN_I2C_SCL);
    cfg.mode = GPIO_MODE_INPUT_OUTPUT_OD;
    cfg.pull_up_en = GPIO_PULLUP_ENABLE;
    cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    cfg.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&cfg);
    bb_sda_rel();
    bb_scl_rel();
    esp_rom_delay_us(50);
    bb_i2c_recover();
}

static void bb_i2c_start(void)
{
    bb_sda_rel();
    esp_rom_delay_us(kI2cDelayUs);
    bb_scl_rel();
    esp_rom_delay_us(kI2cDelayUs);
    bb_sda_low();
    esp_rom_delay_us(kI2cDelayUs);
    bb_scl_low();
    esp_rom_delay_us(kI2cDelayUs);
}

static bool bb_i2c_write_byte(uint8_t byte)
{
    for (int bit = 7; bit >= 0; --bit) {
        if ((byte >> bit) & 1U) { bb_sda_rel(); } else { bb_sda_low(); }
        esp_rom_delay_us(kI2cDelayUs);
        bb_scl_rel();
        esp_rom_delay_us(kI2cDelayUs);
        bb_scl_low();
        esp_rom_delay_us(4);
    }
    bb_sda_rel();
    esp_rom_delay_us(kI2cDelayUs);
    bb_scl_rel();
    esp_rom_delay_us(kI2cDelayUs);
    const bool ack = !bb_sda_vote();
    bb_scl_low();
    esp_rom_delay_us(4);
    return ack;
}

static uint8_t bb_i2c_read_byte(bool send_ack)
{
    uint8_t val = 0;
    bb_sda_rel();
    for (int bit = 7; bit >= 0; --bit) {
        esp_rom_delay_us(kI2cDelayUs);
        bb_scl_rel();
        esp_rom_delay_us(kI2cDelayUs);
        if (bb_sda_vote()) { val |= static_cast<uint8_t>(1U << bit); }
        bb_scl_low();
        esp_rom_delay_us(4);
    }
    if (send_ack) { bb_sda_low(); } else { bb_sda_rel(); }
    esp_rom_delay_us(kI2cDelayUs);
    bb_scl_rel();
    esp_rom_delay_us(kI2cDelayUs);
    bb_scl_low();
    bb_sda_rel();
    esp_rom_delay_us(4);
    return val;
}

static bool bb_i2c_write(uint8_t addr7, const uint8_t *data, size_t len)
{
    bb_i2c_start();
    if (!bb_i2c_write_byte(static_cast<uint8_t>(addr7 << 1))) {
        bb_i2c_stop();
        bb_i2c_recover();
        return false;
    }
    for (size_t i = 0; i < len; ++i) {
        if (!bb_i2c_write_byte(data[i])) {
            bb_i2c_stop();
            bb_i2c_recover();
            return false;
        }
    }
    bb_i2c_stop();
    return true;
}

static bool bb_i2c_write_read(uint8_t addr7, const uint8_t *tx, size_t tx_len, uint8_t *rx, size_t rx_len)
{
    bb_i2c_start();
    if (!bb_i2c_write_byte(static_cast<uint8_t>(addr7 << 1))) {
        bb_i2c_stop();
        bb_i2c_recover();
        return false;
    }
    for (size_t i = 0; i < tx_len; ++i) {
        if (!bb_i2c_write_byte(tx[i])) {
            bb_i2c_stop();
            bb_i2c_recover();
            return false;
        }
    }
    bb_i2c_start();
    if (!bb_i2c_write_byte(static_cast<uint8_t>((addr7 << 1) | 1U))) {
        bb_i2c_stop();
        bb_i2c_recover();
        return false;
    }
    for (size_t i = 0; i < rx_len; ++i) {
        rx[i] = bb_i2c_read_byte(i + 1U < rx_len);
    }
    bb_i2c_stop();
    return true;
}

static bool display_commands(const uint8_t *commands, size_t size)
{
    uint8_t packet[32] = {};
    if (size > sizeof(packet) - 1U) { return false; }
    memcpy(packet + 1, commands, size);
    return bb_i2c_write(APP_OLED_ADDRESS, packet, size + 1U);
}

static void glyph(char ch, uint8_t out[5])
{
    static const char alphabet[] = " ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789:.-/%!?()+";
    static const uint8_t font[][5] = {
        {0,0,0,0,0},{126,17,17,17,126},{127,73,73,73,54},{62,65,65,65,34},
        {127,65,65,34,28},{127,73,73,73,65},{127,9,9,9,1},{62,65,73,73,122},
        {127,8,8,8,127},{0,65,127,65,0},{32,64,65,63,1},{127,8,20,34,65},
        {127,64,64,64,64},{127,2,12,2,127},{127,4,8,16,127},{62,65,65,65,62},
        {127,9,9,9,6},{62,65,81,33,94},{127,9,25,41,70},{38,73,73,73,50},
        {1,1,127,1,1},{63,64,64,64,63},{31,32,64,32,31},{63,64,56,64,63},
        {99,20,8,20,99},{7,8,112,8,7},{97,81,73,69,67},
        {62,81,73,69,62},{0,66,127,64,0},{98,81,73,73,70},{34,65,73,73,54},
        {24,20,18,127,16},{39,69,69,69,57},{60,74,73,73,48},{1,113,9,5,3},
        {54,73,73,73,54},{6,73,73,41,30},{0,54,54,0,0},{0,96,96,0,0},
        {8,8,8,8,8},{32,16,8,4,2},{99,19,8,100,99},{0,0,95,0,0},
        {2,1,81,9,6},{0,28,34,65,0},{0,65,34,28,0},{8,8,62,8,8}
    };
    if (ch >= 'a' && ch <= 'z') { ch = static_cast<char>(ch - 'a' + 'A'); }
    const char *found = strchr(alphabet, ch);
    const size_t index = found == nullptr ? 0U : static_cast<size_t>(found - alphabet);
    memcpy(out, font[index], 5);
}

static portMUX_TYPE ow_lock = portMUX_INITIALIZER_UNLOCKED;

static bool ow_reset(void)
{
    const gpio_num_t pin = static_cast<gpio_num_t>(PIN_DS18B20);
    gpio_set_direction(pin, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_set_pull_mode(pin, GPIO_PULLUP_ONLY);
    portENTER_CRITICAL(&ow_lock);
    gpio_set_level(pin, 0);
    esp_rom_delay_us(480);
    gpio_set_level(pin, 1);
    esp_rom_delay_us(70);
    const int presence = gpio_get_level(pin);
    portEXIT_CRITICAL(&ow_lock);
    esp_rom_delay_us(410);
    return presence == 0;
}

static void ow_write_bit(uint8_t bit)
{
    const gpio_num_t pin = static_cast<gpio_num_t>(PIN_DS18B20);
    portENTER_CRITICAL(&ow_lock);
    gpio_set_level(pin, 0);
    esp_rom_delay_us(bit ? 6 : 60);
    gpio_set_level(pin, 1);
    portEXIT_CRITICAL(&ow_lock);
    esp_rom_delay_us(bit ? 64 : 10);
}

static uint8_t ow_read_bit(void)
{
    const gpio_num_t pin = static_cast<gpio_num_t>(PIN_DS18B20);
    portENTER_CRITICAL(&ow_lock);
    gpio_set_level(pin, 0);
    esp_rom_delay_us(3);
    gpio_set_level(pin, 1);
    esp_rom_delay_us(10);
    const uint8_t bit = static_cast<uint8_t>(gpio_get_level(pin));
    portEXIT_CRITICAL(&ow_lock);
    esp_rom_delay_us(53);
    return bit;
}

static void ow_write_byte(uint8_t byte)
{
    for (int i = 0; i < 8; ++i) { ow_write_bit((byte >> i) & 1U); }
}

static uint8_t ow_read_byte(void)
{
    uint8_t val = 0;
    for (int i = 0; i < 8; ++i) {
        if (ow_read_bit()) { val |= static_cast<uint8_t>(1U << i); }
    }
    return val;
}

static uint8_t ow_crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = 0;
    for (size_t i = 0; i < len; ++i) {
        uint8_t in = data[i];
        for (int b = 0; b < 8; ++b) {
            const uint8_t mix = (crc ^ in) & 1U;
            crc >>= 1;
            if (mix) { crc ^= 0x8CU; }
            in >>= 1;
        }
    }
    return crc;
}

static void probe_ds18b20(void)
{
    if (ow_reset()) {
        ow_write_byte(kSkipRom);
        ow_write_byte(kConvert);
        conversion_pending = true;
        conversion_at = esp_timer_get_time();
        ESP_LOGI("spindle_io", "DS18B20 detected on GPIO %d (bit-banged 1-Wire)", PIN_DS18B20);
    }
}
}

bool spindle_io_init(void)
{
    /* 1. Safe initial output states: Buzzer OFF, Motor OFF, LEDs OFF (respects LEDS_ACTIVE_LOW). */
    const int led_off = LEDS_ACTIVE_LOW ? 1 : 0;
    gpio_set_level(static_cast<gpio_num_t>(PIN_BUZZER), 0);
    gpio_set_direction(static_cast<gpio_num_t>(PIN_BUZZER), GPIO_MODE_OUTPUT);
    gpio_set_level(static_cast<gpio_num_t>(PIN_MOTOR_AIN1), 0);
    gpio_set_direction(static_cast<gpio_num_t>(PIN_MOTOR_AIN1), GPIO_MODE_OUTPUT);
    gpio_set_level(static_cast<gpio_num_t>(PIN_MOTOR_PWMA), 0);
    gpio_set_direction(static_cast<gpio_num_t>(PIN_MOTOR_PWMA), GPIO_MODE_OUTPUT);

    gpio_set_level(static_cast<gpio_num_t>(PIN_LED_D3), led_off);
    gpio_set_direction(static_cast<gpio_num_t>(PIN_LED_D3), GPIO_MODE_OUTPUT);
    gpio_set_level(static_cast<gpio_num_t>(PIN_LED_D4), led_off);
    gpio_set_direction(static_cast<gpio_num_t>(PIN_LED_D4), GPIO_MODE_OUTPUT);

    /* 2. Isolated LEDC Timers:
     *    - Motor PWMA  -> Timer 0, Channel 0 (20 kHz, 8-bit)
     *    - Piezo BZ1   -> Timer 1, Channel 2 (2.7 kHz, 8-bit) — NEVER shares Timer 0! */
    ledc_timer_config_t motor_timer = {};
    motor_timer.speed_mode = LEDC_LOW_SPEED_MODE;
    motor_timer.duty_resolution = LEDC_TIMER_8_BIT;
    motor_timer.timer_num = LEDC_TIMER_0;
    motor_timer.freq_hz = MOTOR_PWM_HZ;
    motor_timer.clk_cfg = LEDC_AUTO_CLK;

    ledc_channel_config_t motor_ch = {};
    motor_ch.gpio_num = PIN_MOTOR_PWMA;
    motor_ch.speed_mode = LEDC_LOW_SPEED_MODE;
    motor_ch.channel = static_cast<ledc_channel_t>(MOTOR_LEDC_CH);
    motor_ch.timer_sel = LEDC_TIMER_0;
    motor_ch.duty = 0;

    ledc_timer_config_t buz_timer = {};
    buz_timer.speed_mode = LEDC_LOW_SPEED_MODE;
    buz_timer.duty_resolution = LEDC_TIMER_8_BIT;
    buz_timer.timer_num = LEDC_TIMER_1;
    buz_timer.freq_hz = BUZZER_FREQ_HZ;
    buz_timer.clk_cfg = LEDC_AUTO_CLK;

    ledc_channel_config_t buz_ch = {};
    buz_ch.gpio_num = PIN_BUZZER;
    buz_ch.speed_mode = LEDC_LOW_SPEED_MODE;
    buz_ch.channel = static_cast<ledc_channel_t>(BUZZER_LEDC_CH);
    buz_ch.timer_sel = LEDC_TIMER_1;
    buz_ch.duty = 0;

    if (!check(ledc_timer_config(&motor_timer), "Motor PWM timer") ||
        !check(ledc_channel_config(&motor_ch), "Motor PWM channel") ||
        !check(ledc_timer_config(&buz_timer), "Buzzer PWM timer") ||
        !check(ledc_channel_config(&buz_ch), "Buzzer PWM channel")) {
        return false;
    }

    /* 3. IR Tachometer input on GPIO 6 & Speed/Cal Button on RX (GPIO 20, active-LOW to GND). */
    gpio_config_t ir_cfg = {};
    ir_cfg.pin_bit_mask = (1ULL << PIN_IR_TACH);
    ir_cfg.mode = GPIO_MODE_INPUT;
    ir_cfg.pull_up_en = GPIO_PULLUP_ENABLE;
    if (!check(gpio_config(&ir_cfg), "IR input") ||
        !check(gpio_install_isr_service(ESP_INTR_FLAG_IRAM), "ISR service") ||
        !check(gpio_set_intr_type(static_cast<gpio_num_t>(PIN_IR_TACH), GPIO_INTR_NEGEDGE), "IR edge") ||
        !check(gpio_isr_handler_add(static_cast<gpio_num_t>(PIN_IR_TACH), ir_edge, nullptr), "IR ISR")) {
        return false;
    }

    gpio_reset_pin(static_cast<gpio_num_t>(PIN_SPEED_BTN));
    gpio_config_t btn_cfg = {};
    btn_cfg.pin_bit_mask = (1ULL << PIN_SPEED_BTN);
    btn_cfg.mode = GPIO_MODE_INPUT;
    btn_cfg.pull_up_en = GPIO_PULLUP_ENABLE;
    btn_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    btn_cfg.intr_type = GPIO_INTR_DISABLE;
    (void)gpio_config(&btn_cfg);

    /* 4. USB Serial/JTAG console (115200 baud) */
    if (!usb_serial_jtag_is_driver_installed()) {
        usb_serial_jtag_driver_config_t usb = {};
        usb.tx_buffer_size = 2048;
        usb.rx_buffer_size = 256;
        if (!check(usb_serial_jtag_driver_install(&usb), "USB CDC")) { return false; }
    }

    owner = xTaskGetCurrentTaskHandle();
    esp_timer_create_args_t wake = {};
    wake.callback = timer_wake;
    wake.name = "sample_wake";
    if (!check(esp_timer_create(&wake, &wake_timer), "sample timer")) { return false; }

    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_err = nvs_flash_init();
    }
    nvs_ready = check(nvs_err, "NVS init");

    /* 5. Shared EMI-hardened bit-banged I2C Bus (MPU-6050 @ 0x68 + 0.96" OLED @ 0x3C) */
    bb_i2c_init();

    /* 180-degree rotated orientation: 0xA0 (SEG normal) + 0xC0 (COM normal) */
    const uint8_t init[] = {0xAE,0xD5,0x80,0xA8,0x3F,0xD3,0,0x40,0x8D,0x14,0x20,0,0xA0,0xC0,0xDA,0x12,0x81,0x7F,0xD9,0xF1,0xDB,0x40,0xA4,0xA6,0xAF};
    display_ready = display_commands(init, sizeof(init));

    /* 6. Non-blocking bit-banged 1-Wire DS18B20 on GPIO 1 (avoids RMT channel issues) */
    probe_ds18b20();
    return check(dsps_fft2r_init_fc32(fft_table, kSamples), "float FFT init");
}

int64_t spindle_io_now_us(void) { return esp_timer_get_time(); }

bool spindle_io_wait(int64_t deadline_us)
{
    const int64_t remaining = deadline_us - esp_timer_get_time();
    if (remaining <= 0) { return true; }
    if (remaining <= 12000LL) {
        esp_rom_delay_us(static_cast<uint32_t>(remaining));
        return true;
    }
    vTaskDelay(pdMS_TO_TICKS(remaining / 1000LL));
    return true;
}

bool spindle_io_mpu_init(void)
{
    MotorQuietGuard quiet;
    uint8_t identity = 0;
    const uint8_t who = 0x75;
    const uint8_t addrs[2] = {0x68, 0x69};
    bool found = false;
    for (uint8_t a : addrs) {
        if (bb_i2c_write_read(a, &who, 1, &identity, 1)) {
            mpu_addr = a;
            found = true;
            break;
        }
    }
    if (!found) {
        ESP_LOGD("spindle_io", "MPU NACK on 0x68/0x69 (SDA=%d SCL=%d)", gpio_get_level(kSda), gpio_get_level(kScl));
        return false;
    }
    /* Accept genuine MPU-6050 (0x68) and common clone WHO_AM_I IDs (0x70, 0x71, 0x98). */
    const bool id_ok = (identity == 0x68 || identity == 0x70 || identity == 0x71 || identity == 0x98);
    if (!id_ok) {
        ESP_LOGW("spindle_io", "Unexpected MPU WHO_AM_I=0x%02x @ 0x%02x", identity, mpu_addr);
        return false;
    }
    const uint8_t registers[][2] = {{0x6B, 0x00}, {0x1A, 0x02}, {0x1C, 0x10}, {0x19, 0x03}};
    for (const auto &reg : registers) {
        if (!bb_i2c_write(mpu_addr, reg, 2)) { return false; }
    }
    ESP_LOGI("spindle_io", "MPU-6050 ready (addr=0x%02x WHO_AM_I=0x%02x, EMI-blanked SW I2C)", mpu_addr, identity);
    return true;
}

bool spindle_io_accel(float *x_g, float *y_g)
{
    uint8_t data[6];
    const uint8_t reg = 0x3B;
    if (x_g == nullptr || y_g == nullptr) { return false; }
    MotorQuietGuard quiet;
    if (!bb_i2c_write_read(mpu_addr, &reg, 1, data, sizeof(data)) &&
        !bb_i2c_write_read(mpu_addr, &reg, 1, data, sizeof(data))) {
        return false;
    }
    const int32_t x = (static_cast<int32_t>(data[0]) << 8) | data[1];
    const int32_t y = (static_cast<int32_t>(data[2]) << 8) | data[3];
    *x_g = static_cast<float>(x >= 32768 ? x - 65536 : x) / 4096.0f;
    *y_g = static_cast<float>(y >= 32768 ? y - 65536 : y) / 4096.0f;
    return true;
}

bool spindle_io_motor(uint8_t duty)
{
    const ledc_channel_t ch = static_cast<ledc_channel_t>(MOTOR_LEDC_CH);
    if (duty == 0) {
        motor_active_duty = 0;
        if (gpio_set_level(static_cast<gpio_num_t>(PIN_MOTOR_AIN1), 0) != ESP_OK) { return false; }
        return ledc_set_duty(LEDC_LOW_SPEED_MODE, ch, 0) == ESP_OK &&
               ledc_update_duty(LEDC_LOW_SPEED_MODE, ch) == ESP_OK;
    }
    if (gpio_set_level(static_cast<gpio_num_t>(PIN_MOTOR_AIN1), BOARD_MOTOR_FORWARD_LEVEL) != ESP_OK) {
        return false;
    }
    /* Smooth 300 ms soft-start ramp to prevent brushed-motor inrush voltage sag */
    if (motor_active_duty == 0) {
        for (int step = 1; step <= 15; ++step) {
            const uint32_t d = (static_cast<uint32_t>(duty) * static_cast<uint32_t>(step)) / 15U;
            (void)ledc_set_duty(LEDC_LOW_SPEED_MODE, ch, d);
            (void)ledc_update_duty(LEDC_LOW_SPEED_MODE, ch);
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        vTaskDelay(pdMS_TO_TICKS(200)); /* Let RPM & power rail settle before I2C sampling */
    } else {
        if (ledc_set_duty(LEDC_LOW_SPEED_MODE, ch, duty) != ESP_OK ||
            ledc_update_duty(LEDC_LOW_SPEED_MODE, ch) != ESP_OK) { return false; }
    }
    motor_active_duty = duty;
    return true;
}

bool spindle_io_outputs(bool green, bool red, bool buzzer)
{
    const int on_lvl  = LEDS_ACTIVE_LOW ? 0 : 1;
    const int off_lvl = LEDS_ACTIVE_LOW ? 1 : 0;
    const esp_err_t a = gpio_set_level(static_cast<gpio_num_t>(PIN_LED_D3), green ? on_lvl : off_lvl);
    const esp_err_t b = gpio_set_level(static_cast<gpio_num_t>(PIN_LED_D4), red ? on_lvl : off_lvl);
    const ledc_channel_t bch = static_cast<ledc_channel_t>(BUZZER_LEDC_CH);
    const esp_err_t c = ledc_set_duty(LEDC_LOW_SPEED_MODE, bch, buzzer ? APP_BUZZER_DUTY : 0U);
    const esp_err_t d = ledc_update_duty(LEDC_LOW_SPEED_MODE, bch);
    return a == ESP_OK && b == ESP_OK && c == ESP_OK && d == ESP_OK;
}

/* Speed/Calibration push-button on RX (GPIO 20), wired to GND with internal pull-up. */
bool spindle_io_button(void)
{
    return gpio_get_level(static_cast<gpio_num_t>(PIN_SPEED_BTN)) == 0;
}

int spindle_io_command(void)
{
    uint8_t byte;
    return usb_serial_jtag_read_bytes(&byte, 1, 0) == 1 ? byte : -1;
}

bool spindle_io_write(const char *text)
{
    if (text == nullptr) { return false; }
    const size_t length = strlen(text);
    return usb_serial_jtag_write_bytes(text, length, 0) == static_cast<int>(length);
}

uint32_t spindle_io_hall(bool enable, int64_t *span_us)
{
    portENTER_CRITICAL(&ir_lock);
    counting = enable;
    if (enable) {
        pulses = 0;
        first_ir_edge_us = 0;
        last_ir_edge_us = 0;
    }
    const uint32_t snapshot = pulses;
    const int64_t span = (pulses >= 2U) ? (last_ir_edge_us - first_ir_edge_us) : 0;
    portEXIT_CRITICAL(&ir_lock);
    if (span_us != nullptr) { *span_us = span; }
    return snapshot;
}

bool spindle_io_temperature(float *temperature_c, int64_t *valid_at_us)
{
    if (temperature_c == nullptr || valid_at_us == nullptr) { return false; }
    bool fresh = false;
    const int64_t now = esp_timer_get_time();

    if (conversion_pending && (now - conversion_at >= 750000LL)) {
        if (ow_reset()) {
            ow_write_byte(kSkipRom);
            ow_write_byte(0xBE); /* Read Scratchpad */
            uint8_t sp[9];
            for (int i = 0; i < 9; ++i) { sp[i] = ow_read_byte(); }
            if (ow_crc8(sp, 8) == sp[8]) {
                const int16_t raw = static_cast<int16_t>((static_cast<uint16_t>(sp[1]) << 8) | sp[0]);
                const float measured = static_cast<float>(raw) / 16.0f;
                if (std::isfinite(measured) && measured > -40.0f && measured < 125.0f && measured != 85.0f) {
                    last_temperature = measured;
                    temperature_at = now;
                    fresh = true;
                }
            }
        }
        conversion_pending = false;
    }
    if (!conversion_pending && (now - last_temp_retry_at >= 1000000LL)) {
        last_temp_retry_at = now;
        if (ow_reset()) {
            ow_write_byte(kSkipRom);
            ow_write_byte(kConvert);
            conversion_pending = true;
            conversion_at = esp_timer_get_time();
        }
    }
    *temperature_c = last_temperature;
    *valid_at_us = temperature_at;
    return fresh;
}

bool spindle_io_display(const char rows[5][32])
{
    if (!display_ready || rows == nullptr) { return false; }
    static uint8_t framebuffer[1024];
    memset(framebuffer, 0, sizeof(framebuffer));
    const unsigned pages[] = {0, 1, 3, 5, 7};
    for (unsigned row = 0; row < 5; ++row) {
        for (unsigned col = 0; col < 21 && rows[row][col] != '\0'; ++col) {
            glyph(rows[row][col], &framebuffer[pages[row] * 128U + col * 6U]);
        }
    }
    /* Send all 8 pages (0..7) so spacer rows (2,4,6) stay pitch-black with zero power-on snow/lines! */
    bool ok = true;
    uint8_t page_pkt[129];
    page_pkt[0] = 0x40;
    for (uint8_t pg = 0; pg < 8; ++pg) {
        const uint8_t range[] = {0x21, 0, 127, 0x22, pg, pg};
        memcpy(page_pkt + 1, &framebuffer[pg * 128U], 128U);
        {
            MotorQuietGuard quiet;
            if (!display_commands(range, sizeof(range)) ||
                !bb_i2c_write(APP_OLED_ADDRESS, page_pkt, sizeof(page_pkt))) {
                ok = false;
            }
        }
        if (motor_active_duty != 0) { esp_rom_delay_us(4000); } /* Keep motor torque smooth between pages */
    }
    return ok;
}

bool spindle_io_baseline(uint8_t operation, float baseline[10])
{
    if (!nvs_ready || baseline == nullptr || operation > 2) { return false; }
    nvs_handle_t handle;
    if (nvs_open("spindle", operation == 0 ? NVS_READONLY : NVS_READWRITE, &handle) != ESP_OK) { return false; }
    BaselineRecord record = {};
    esp_err_t error = ESP_FAIL;
    if (operation == 0) {
        size_t size = sizeof(record);
        error = nvs_get_blob(handle, "baseline_v2", &record, &size);
        if (error == ESP_OK && (size != sizeof(record) || record.version != kRecordVersion ||
            record.model != kModelIdentity || record.count != 10 || record.checksum != record_checksum(record))) {
            error = ESP_ERR_INVALID_STATE;
        }
        if (error == ESP_OK) {
            for (float value : record.values) {
                if (!std::isfinite(value) || value < 0.0f) { error = ESP_ERR_INVALID_ARG; }
            }
        }
        if (error == ESP_OK) { memcpy(baseline, record.values, sizeof(record.values)); }
    } else if (operation == 1) {
        record.version = kRecordVersion;
        record.model = kModelIdentity;
        record.count = 10;
        error = ESP_OK;
        for (unsigned i = 0; i < 10; ++i) {
            if (!std::isfinite(baseline[i]) || baseline[i] < 0.0f) { error = ESP_ERR_INVALID_ARG; }
            record.values[i] = baseline[i];
        }
        if (error == ESP_OK) {
            record.checksum = record_checksum(record);
            error = nvs_set_blob(handle, "baseline_v2", &record, sizeof(record));
        }
        if (error == ESP_OK) { error = nvs_commit(handle); }
    } else {
        error = nvs_erase_key(handle, "baseline_v2");
        if (error == ESP_ERR_NVS_NOT_FOUND) { error = ESP_OK; }
        if (error == ESP_OK) { error = nvs_commit(handle); }
    }
    nvs_close(handle);
    return error == ESP_OK;
}

bool spindle_io_fft(const float *samples, float *magnitudes)
{
    if (samples == nullptr || magnitudes == nullptr) { return false; }
    for (int i = 0; i < kSamples; ++i) {
        const float hann = 0.5f * (1.0f - cosf(2.0f * kPi * static_cast<float>(i) / static_cast<float>(kSamples - 1)));
        fft_data[2 * i] = samples[i] * hann;
        fft_data[2 * i + 1] = 0.0f;
    }
    if (dsps_fft2r_fc32(fft_data, kSamples) != ESP_OK || dsps_bit_rev_fc32(fft_data, kSamples) != ESP_OK) {
        return false;
    }
    for (int k = 0; k < kBins; ++k) {
        magnitudes[k] = hypotf(fft_data[2 * k], fft_data[2 * k + 1]) * (2.0f / static_cast<float>(kSamples));
    }
    return true;
}