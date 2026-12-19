/** @file spindle_service.h
 * Single-owner diagnostic lifecycle and user interaction.
 */
#ifndef SPINDLE_SERVICE_H
#define SPINDLE_SERVICE_H
#ifdef __cplusplus
extern "C" {
#endif
/** @brief Initialize safe outputs then run the diagnostic controller forever.
 * @note Call once from app_start; owns the calling task and all model mutation.
 * Initialization failures leave outputs inactive and return to app_start.
 */
void spindle_service_run(void);
#ifdef __cplusplus
}
#endif
#endif
