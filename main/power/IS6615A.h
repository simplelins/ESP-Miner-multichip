#ifndef IS6615A_H_
#define IS6615A_H_

#include <stdbool.h>
#include "esp_check.h"

#define IS6615A_VRFS 0.997

esp_err_t IS6615A_test(void);
esp_err_t IS6615A_init(void);
esp_err_t IS6615A_set_voltage(float vin);
// Read measured input voltage in millivolts (board-scaled) 
// returns the actual, measured output voltage in volt for BM1397/1366/1368/1370.
float IS6615A_read_vout_mv();
// Read measured input voltage in millivolts (board-scaled) 
// returns the input voltage in volt of power chip.
float IS6615A_get_vin_mv();
// Read measured output current in mA (board-scaled). Returns ESP_OK and places
// current value in `ma` when supported.
float IS6615A_read_current_ma();
// Read measured temperature in degree Celsius (if supported by device)
float IS6615A_read_temperature();

#endif /* IS6615A_H_ */
