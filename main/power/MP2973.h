#ifndef MP2973_H_
#define MP2973_H_

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

// Initialize driver with configuration and optional hw callbacks. The driver
// will create a monitoring task if `start_monitor_task` is true.
esp_err_t mp2973_init();
float mp2973_read_temperature();
float mp2973_read_current_ma();
float mp2973_get_power();
esp_err_t mp2973_set_voltage(float v);
float mp2973_get_vin_mv();
float mp2973_get_vout_mv();

#endif // MP2973_H_
