#ifndef SOLAR_POWER_MONITOR_TASK_H
#define SOLAR_POWER_MONITOR_TASK_H

#include "global_state.h"

esp_err_t init_solar_power_monitor();
bool should_shutdown();
void solar_power_monitor_task(void *pvParameters);

#endif // SOLAR_POWER_MONITOR_TASK_H