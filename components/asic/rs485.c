#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/uart.h"
#include "driver/gpio.h"

#include "esp_log.h"
#include "soc/uart_struct.h"

#include "rs485.h"
#include "utils.h"

#define UART_FREQ 9600
#define RS485_TXD_PIN 43
#define RS485_RXD_PIN 44
#define RS485_DE_PIN 21
#define RS485_BUF_SIZE 1024
#define BUF_SIZE RS485_BUF_SIZE
#define RS485_UART_NUM UART_NUM_3
static const char *TAG = "rs485";

esp_err_t RS485_init(void)
{
    ESP_LOGI(TAG, "Initializing RS485");

    // Configure GPIO21 as output for DE control
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << RS485_DE_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK_WITHOUT_ABORT(gpio_config(&io_conf));

    // Set DE to 0 (receive mode)
    gpio_set_level(RS485_DE_PIN, 0);

    // Configure UART0 parameters
    uart_config_t uart_config = {
        .baud_rate = UART_FREQ,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 122,
    };
    // Configure UART0 parameters
    ESP_ERROR_CHECK_WITHOUT_ABORT(uart_param_config(RS485_UART_NUM, &uart_config));
    ESP_ERROR_CHECK_WITHOUT_ABORT(uart_set_pin(UART_NUM_0, 45, 46, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    // Set UART0 pins (TX: GPIO43, RX: GPIO44)
    ESP_ERROR_CHECK_WITHOUT_ABORT(uart_set_pin(RS485_UART_NUM, RS485_TXD_PIN, RS485_RXD_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    // Install UART driver
    return uart_driver_install(RS485_UART_NUM, BUF_SIZE * 2, BUF_SIZE * 2, 0, NULL, 0);
}

bool RS485_is_initialized(void)
{
    return uart_is_driver_installed(RS485_UART_NUM);
}

esp_err_t RS485_set_baud(int baud)
{
    ESP_LOGI(TAG, "Changing RS485 UART baud to %i", baud);

    // Make sure that we are done writing before setting a new baudrate.
    ESP_ERROR_CHECK_WITHOUT_ABORT(uart_wait_tx_done(RS485_UART_NUM, 1000 / portTICK_PERIOD_MS));

    ESP_ERROR_CHECK_WITHOUT_ABORT(uart_set_baudrate(RS485_UART_NUM, baud));

    return ESP_OK;
}

int RS485_send(uint8_t *data, int len, bool debug)
{
    if (debug)
    {
        printf("rs485 tx: ");
        prettyHex((unsigned char *)data, len);
        printf("\n");
    }

    // Set DE to 1 (transmit mode)
    gpio_set_level(RS485_DE_PIN, 1);

    // Send data
    int ret = uart_write_bytes(RS485_UART_NUM, (const char *)data, len);

    // Wait for transmission to complete
    uart_wait_tx_done(RS485_UART_NUM, 100 / portTICK_PERIOD_MS);

    // Set DE to 0 (receive mode)
    gpio_set_level(RS485_DE_PIN, 0);

    return ret;
}

/// @brief waits for a RS485 response from the device
/// @param buf buffer to read data into
/// @param size buffer size
/// @param timeout_ms number of ms to wait before timing out
/// @return number of bytes read, or -1 on error
int16_t RS485_rx(uint8_t *buf, uint16_t size, uint16_t timeout_ms)
{
    // Ensure DE is 0 (receive mode)
    gpio_set_level(RS485_DE_PIN, 0);

    int16_t bytes_read = uart_read_bytes(RS485_UART_NUM, buf, size, timeout_ms / portTICK_PERIOD_MS);

    #if 0  // Debug if needed
    size_t buff_len = 0;
    if (bytes_read > 0) {
        uart_get_buffered_data_len(RS485_UART_NUM, &buff_len);
        printf("rs485 rx: ");
        prettyHex((unsigned char*) buf, bytes_read);
        printf(" [%d]\n", buff_len);
    }
    #endif

    return bytes_read;
}

void RS485_clear_buffer(void)
{
    uart_flush(RS485_UART_NUM);
}

// MODBUS RTU CRC16 calculation
uint16_t RS485_modbus_crc16(uint8_t *buffer, uint16_t length)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < length; i++) {
        crc ^= buffer[i];
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x0001) {
                crc = (crc >> 1) ^ 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

// Read Holding Registers (Function Code 0x03)
int RS485_modbus_read_holding_registers(uint8_t slave_addr, uint16_t start_addr, uint16_t quantity, uint16_t *response)
{
    uint8_t request[8];
    uint8_t response_buf[256];
    int response_len;

    // Build request frame
    request[0] = slave_addr;
    request[1] = 0x03;  // Function code
    request[2] = (start_addr >> 8) & 0xFF;
    request[3] = start_addr & 0xFF;
    request[4] = (quantity >> 8) & 0xFF;
    request[5] = quantity & 0xFF;

    uint16_t crc = RS485_modbus_crc16(request, 6);
    request[6] = crc & 0xFF;
    request[7] = (crc >> 8) & 0xFF;

    // Send request
    if (RS485_send(request, 8, false) != 8) {
        ESP_LOGE(TAG, "Failed to send MODBUS request");
        return -1;
    }

    // Receive response
    response_len = RS485_rx(response_buf, sizeof(response_buf), 1000);  // 1s timeout
    if (response_len < 5) {
        ESP_LOGE(TAG, "Invalid MODBUS response length: %d", response_len);
        return -1;
    }

    // Check slave address and function code
    if (response_buf[0] != slave_addr || response_buf[1] != 0x03) {
        ESP_LOGE(TAG, "MODBUS response error: addr=%d, func=%d", response_buf[0], response_buf[1]);
        return -1;
    }

    // Check CRC
    uint16_t received_crc = (response_buf[response_len - 1] << 8) | response_buf[response_len - 2];
    uint16_t calculated_crc = RS485_modbus_crc16(response_buf, response_len - 2);
    if (received_crc != calculated_crc) {
        ESP_LOGE(TAG, "MODBUS CRC error");
        return -1;
    }

    // Extract data
    uint8_t byte_count = response_buf[2];
    if (byte_count != quantity * 2 || response_len != 5 + byte_count) {
        ESP_LOGE(TAG, "MODBUS data length mismatch");
        return -1;
    }

    for (int i = 0; i < quantity; i++) {
        response[i] = (response_buf[3 + i * 2] << 8) | response_buf[4 + i * 2];
    }

    return quantity;
}

// Write Single Register (Function Code 0x06)
int RS485_modbus_write_single_register(uint8_t slave_addr, uint16_t reg_addr, uint16_t value)
{
    uint8_t request[8];
    uint8_t response_buf[8];
    int response_len;

    // Build request frame
    request[0] = slave_addr;
    request[1] = 0x06;  // Function code
    request[2] = (reg_addr >> 8) & 0xFF;
    request[3] = reg_addr & 0xFF;
    request[4] = (value >> 8) & 0xFF;
    request[5] = value & 0xFF;

    uint16_t crc = RS485_modbus_crc16(request, 6);
    request[6] = crc & 0xFF;
    request[7] = (crc >> 8) & 0xFF;

    // Send request
    if (RS485_send(request, 8, false) != 8) {
        ESP_LOGE(TAG, "Failed to send MODBUS write request");
        return -1;
    }

    // Receive response (should echo the request)
    response_len = RS485_rx(response_buf, sizeof(response_buf), 1000);
    if (response_len != 8) {
        ESP_LOGE(TAG, "Invalid MODBUS write response length: %d", response_len);
        return -1;
    }

    // Check if response matches request
    if (memcmp(request, response_buf, 8) != 0) {
        ESP_LOGE(TAG, "MODBUS write response mismatch");
        return -1;
    }

    return 0;
}
