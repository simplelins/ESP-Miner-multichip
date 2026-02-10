#ifndef RS485_H
#define RS485_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

// 模拟串口句柄
typedef void* soft_uart_handle_t;

// 初始化模拟串口
soft_uart_handle_t soft_uart_init();

// 发送单个字节
void soft_uart_write_byte(soft_uart_handle_t handle, uint8_t data);

// 发送字符串
void soft_uart_write_string(soft_uart_handle_t handle, const char* str);

// 发送数据缓冲
void soft_uart_write_buffer(soft_uart_handle_t handle, const uint8_t* buffer, size_t len);

// 检查是否有数据可读
bool soft_uart_available(soft_uart_handle_t handle);

// 读取单个字节（非阻塞）
int soft_uart_read_byte(soft_uart_handle_t handle);

// 读取多个字节
size_t soft_uart_read_bytes(soft_uart_handle_t handle, uint8_t* buffer, size_t len, TickType_t timeout);

// 释放模拟串口资源
void soft_uart_deinit(soft_uart_handle_t handle);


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