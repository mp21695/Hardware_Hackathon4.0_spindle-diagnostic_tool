/** @file spindle_io.h
 * Hardware contract for the single-owner spindle service; buffers are borrowed.
 */
#ifndef SPINDLE_IO_H
#define SPINDLE_IO_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
/** @brief Initialize inactive outputs first, then buses and timing resources.
 * @return true when required platform resources exist; motor remains stopped.
 * @note Called once from application startup; may block during device discovery.
 */
bool spindle_io_init(void);
/** @brief Return monotonic microseconds since boot; task-context only. */
int64_t spindle_io_now_us(void);
/** @brief Block until a microsecond deadline using a task notification.
 * @param[in] deadline_us Absolute future time; past deadlines return immediately.
 * @return true if the timer completed, false on timer failure.
 */
bool spindle_io_wait(int64_t deadline_us);
/** @brief Read one checked MPU X/Y pair in g.
 * @param[out] x_g Non-null X destination, changed only on success.
 * @param[out] y_g Non-null Y destination, changed only on success.
 * @return true on a successful six-byte burst, false on bus/device failure.
 */
bool spindle_io_accel(float *x_g, float *y_g);
/** @brief Verify and configure MPU, sweeping the bus on failure.
 * @return true when identity and configuration readback match.
 * @note Between-window operation; blocks during bounded I2C transactions.
 */
bool spindle_io_mpu_init(void);
/** @brief Set motor PWM; zero also drives forward-control LOW.
 * @param[in] duty 8-bit duty, 0..255.
 * @return true if all GPIO/LEDC operations succeeded.
 */
bool spindle_io_motor(uint8_t duty);
/** @brief Drive active-high LEDs and buzzer.
 * @param[in] green Green LED on.
 * @param[in] red Red LED on.
 * @param[in] buzzer Buzzer on; caller owns pulse deadline.
 * @return true on success.
 */
bool spindle_io_outputs(bool green, bool red, bool buzzer);
/** @brief Read active-low BOOT button, without debounce. */
bool spindle_io_button(void);
/** @brief Read one USB command without waiting; return -1 when none available. */
int spindle_io_command(void);
/** @brief Try to transmit a bounded message; never wait for a host.
 * @param[in] text Non-null NUL-terminated borrowed string.
 * @return true if all bytes were accepted; false on drop/backpressure.
 */
bool spindle_io_write(const char *text);
/** @brief Enable or disable IR counting with atomic window reset/snapshot.
 * @param[in] enable true resets/enables; false stops counting.
 * @param[out] span_us Optional elapsed microseconds between first and last pulse (0 if <2 pulses).
 * @return Count at snapshot; true calls return zero.
 */
uint32_t spindle_io_hall(bool enable, int64_t *span_us);
/** @brief Retrieve previous temperature and start a new async conversion.
 * @param[out] temperature_c Last valid reading, NAN before first success.
 * @param[out] valid_at_us Timestamp of last valid conversion, zero if none.
 * @return true when a fresh CRC-checked measurement was read.
 * @note Bus activity is bounded; never waits for conversion. Between windows only.
 */
bool spindle_io_temperature(float *temperature_c, int64_t *valid_at_us);
/** @brief Render five 21-character text rows on the SSD1306, outside sampling.
 * @param[in] rows Borrowed five-row text array, each NUL-terminated.
 * @return true on complete transfer, false if display unavailable/I2C failure.
 */
bool spindle_io_display(const char rows[5][32]);
/** @brief Read/write/reset a versioned baseline blob in NVS.
 * @param[in] operation 0=load, 1=save, 2=erase.
 * @param[in,out] baseline Ten floats, finite nonnegative values required for save.
 * @return true on complete validated load or committed change; false otherwise.
 * @note Between windows only; never erases unrelated NVS.
 */
bool spindle_io_baseline(uint8_t operation, float baseline[10]);
/** @brief Execute an unscaled forward float FFT of 512 real samples.
 * @param[in] samples Borrowed 512-float input.
 * @param[out] magnitudes 256 magnitudes scaled by 2/512, symmetric Hann window.
 * @return true on success, false for invalid pointers or backend failure.
 * @note Single-owner scratch storage; not reentrant.
 */
bool spindle_io_fft(const float *samples, float *magnitudes);
#ifdef __cplusplus
}
#endif
#endif
