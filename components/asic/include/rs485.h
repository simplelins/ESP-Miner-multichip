#ifndef RS485_H
#define RS485_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"



esp_err_t RS485_init(void);
bool RS485_is_initialized(void);
esp_err_t RS485_set_baud(int baud);
int RS485_send(uint8_t *data, int len, bool debug);
int16_t RS485_rx(uint8_t *buf, uint16_t size, uint16_t timeout_ms);
void RS485_clear_buffer(void);

// MODBUS RTU functions
uint16_t RS485_modbus_crc16(uint8_t *buffer, uint16_t length);
int RS485_modbus_read_holding_registers(uint8_t slave_addr, uint16_t start_addr, uint16_t quantity, uint16_t *response);
int RS485_modbus_write_single_register(uint8_t slave_addr, uint16_t reg_addr, uint16_t value);

#endif // RS485_H