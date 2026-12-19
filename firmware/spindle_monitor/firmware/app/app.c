/** @file app.c
 * Application startup delegates single-owner spindle lifecycle to the service.
 */
#include "app.h"
#include "spindle_service.h"

void app_start(void)
{
    spindle_service_run();
}
