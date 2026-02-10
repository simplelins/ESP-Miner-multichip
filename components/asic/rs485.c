#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/uart.h"
#include "driver/gpio.h"

#include "esp_log.h"
#include "esp_check.h"
#include "soc/uart_struct.h"

#include "rs485.h"
#include "utils.h"

#define UART_FREQ 9600
#define RS485_TXD_PIN 9
#define RS485_RXD_PIN 10
#define RS485_DE_PIN 21
#define RS485_BUF_SIZE 1024
#define RS485_DATA_8_BITS 8
#define RS485_STOP_BITS_1 1
#define RS485_PARITY_DISABLE 0
#define BUF_SIZE RS485_BUF_SIZE
// #define RS485_UART_NUM UART_NUM_3

static const char *TAG = "rs485";
static soft_uart_handle_t RS485_UART_NUM = NULL;


// 模拟串口内部结构
typedef struct {
    gpio_num_t tx_pin;
    gpio_num_t rx_pin;
    uint32_t bit_duration_us;  // 每个位的持续时间（微秒）
    uint32_t data_bits;
    uint32_t stop_bits;
    uint32_t baud_rate;
    bool parity;
    QueueHandle_t rx_queue;    // 接收队列
    TaskHandle_t rx_task_handle;
    SemaphoreHandle_t rx_start_sem; // 接收起始信号量
    bool is_running;
} soft_uart_t;

// GPIO ISR 处理函数
static void IRAM_ATTR rx_gpio_isr_handler(void* arg) {
    soft_uart_t* uart = (soft_uart_t*)arg;
    BaseType_t high_task_wakeup = pdFALSE;
    // 禁用中断，防止在接收过程中重复触发
    gpio_intr_disable(uart->rx_pin);
    xSemaphoreGiveFromISR(uart->rx_start_sem, &high_task_wakeup);
    if (high_task_wakeup) portYIELD_FROM_ISR();
}

// 计算位持续时间（微秒）
static uint32_t calculate_bit_duration(uint32_t baud_rate) {
    return 1000000 / baud_rate;  // 1秒 = 1,000,000微秒    
    // return 1614906 / baud_rate;  // 1秒 = 1,000,000微秒
}

// GPIO初始化
static void gpio_init(soft_uart_t* uart) {
    // 配置TX引脚为输出
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << uart->tx_pin),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf);
    gpio_set_level(uart->tx_pin, 1);  // 空闲状态为高电平

    // 配置RX引脚为输入，启用上拉电阻
    io_conf.pin_bit_mask = (1ULL << uart->rx_pin);
    io_conf.mode = GPIO_MODE_INPUT;
    io_conf.pull_up_en = GPIO_PULLUP_ENABLE;
    gpio_config(&io_conf);
}

// 计算奇偶校验位
static uint8_t calculate_parity(uint8_t data, bool parity_type) {
    uint8_t parity = 0;
    while (data) {
        parity ^= (data & 0x01);
        data >>= 1;
    }
    return parity_type ? (parity ? 0 : 1) : (parity ? 1 : 0);
}

// 接收任务函数
static void rx_task0(void* arg) {
    soft_uart_t* uart = (soft_uart_t*)arg;
    uint32_t bit_duration_half = uart->bit_duration_us / 2;
    
    // 初始启用中断
    gpio_intr_enable(uart->rx_pin);
    
    while (uart->is_running) {
        // 等待起始位中断（下降沿）
        if (xSemaphoreTake(uart->rx_start_sem, portMAX_DELAY) == pdTRUE) {
            // 检测到起始位，等待半个位时间到起始位中间
            esp_rom_delay_us(bit_duration_half);
            
            // 确认起始位（防抖）
            if (gpio_get_level(uart->rx_pin) == 0) {
                // 等待一个完整的位时间到第一个数据位中间
                esp_rom_delay_us(uart->bit_duration_us);
                
                uint8_t received_byte = 0;
                uint8_t parity_bit = 0;
                
                // 读取数据位
                for (int i = 0; i < uart->data_bits; i++) {
                    received_byte |= (gpio_get_level(uart->rx_pin) << i);
                    esp_rom_delay_us(uart->bit_duration_us);
                }
                
                // 读取奇偶校验位（如果启用）
                if (uart->parity) {
                    parity_bit = gpio_get_level(uart->rx_pin);
                    esp_rom_delay_us(uart->bit_duration_us);
                }
                
                // 校验奇偶位（如果需要）
                if (uart->parity) {
                    uint8_t calc_parity = calculate_parity(received_byte, uart->parity == 1);
                    if (calc_parity != parity_bit) {
                        ESP_LOGE(TAG, "Parity error: got 0x%02X", received_byte);
                    } else {
                        // 检查停止位（简单的帧错误检测）
                        if (gpio_get_level(uart->rx_pin) == 0) {
                            ESP_LOGW(TAG, "Framing error: Stop bit low");
                        }
                        
                        // 将接收到的字节放入队列
                        if (uxQueueSpacesAvailable(uart->rx_queue) > 0) {
                            xQueueSend(uart->rx_queue, &received_byte, 0);
                            // ESP_LOGD(TAG, "Soft UART RX byte: 0x%02X", received_byte); // 移除实时日志以防阻塞
                        } else {
                            // ESP_LOGW(TAG, "Soft UART RX queue full, dropped 0x%02X", received_byte);
                        }
                    }
                } else {
                    // 无校验
                    // 检查停止位（此时处于停止位中间，应为高电平）
                    if (gpio_get_level(uart->rx_pin) == 0) {
                        // ESP_LOGW(TAG, "Framing error: Stop bit low");
                    }
                    
                    // 直接入队
                    if (uxQueueSpacesAvailable(uart->rx_queue) > 0) {
                        xQueueSend(uart->rx_queue, &received_byte, 0);
                        // ESP_LOGD(TAG, "Soft UART RX byte: 0x%02X", received_byte); // 移除实时日志以防阻塞
                    } else {
                        // ESP_LOGW(TAG, "Soft UART RX queue full, dropped 0x%02X", received_byte);
                    }
                }
            } else {
                // ESP_LOGD(TAG, "Soft UART RX start bit false detection");
            }
            
            // 重新启用中断，准备接收下一个起始位
            // 注意：如果当前线上还是低电平（例如Break信号），可能会立即触发还是等待下一个下降沿？
            // GPIO_INTR_NEGEDGE 是边沿触发，所以必须先变高再变低才会触发。
            // 因此是安全的。
            gpio_intr_enable(uart->rx_pin);
        }
    }
    
    vTaskDelete(NULL);
}
// 接收任务函数
static void rx_task(void* arg) {
    soft_uart_t* uart = (soft_uart_t*)arg;
    uint32_t bit_duration_half = uart->bit_duration_us / 2;
    
    // 初始启用中断
    gpio_intr_enable(uart->rx_pin);
    
    while (uart->is_running) {
        // 等待起始位中断（下降沿）
        if (xSemaphoreTake(uart->rx_start_sem, portMAX_DELAY) == pdTRUE) {
            // 检测到起始位，等待半个位时间到起始位中间
            gpio_intr_disable(uart->rx_pin);
            portDISABLE_INTERRUPTS();// 禁用中断确保时序准确
            while (1)
            {   
                int16_t cnt =0;
                while (gpio_get_level(uart->rx_pin) == 1)
                {
                    esp_rom_delay_us(10);
                    cnt++;
                    if (cnt > 350)
                    {
                        break;
                    }
                }
                if (cnt >350)
                {                    
                    gpio_intr_enable(uart->rx_pin);
                    portENABLE_INTERRUPTS();  // 重新启用中断
                    break;  //3.5个字节时间一直为高，数据包结束
                }
                esp_rom_delay_us(bit_duration_half-10);
                // 确认起始位（防抖）
                if (gpio_get_level(uart->rx_pin) == 0) {
                    // 等待一个完整的位时间到第一个数据位中间
                    esp_rom_delay_us(uart->bit_duration_us);                    
                        /* code */
                    uint8_t received_byte = 0;
                    uint8_t parity_bit = 0;
                    
                    // 读取数据位
                    for (int i = 0; i < uart->data_bits; i++) {
                        received_byte |= (gpio_get_level(uart->rx_pin) << i);
                        esp_rom_delay_us(uart->bit_duration_us);
                    }
                    
                    // 读取奇偶校验位（如果启用）
                    if (uart->parity) {
                        parity_bit = gpio_get_level(uart->rx_pin);
                        esp_rom_delay_us(uart->bit_duration_us);
                    }
                    
                    // 校验奇偶位（如果需要）
                    if (uart->parity) {
                        uint8_t calc_parity = calculate_parity(received_byte, uart->parity == 1);
                        if (calc_parity != parity_bit) {
                            ESP_LOGE(TAG, "Parity error: got 0x%02X", received_byte);
                        } else {
                            // 检查停止位（简单的帧错误检测）
                            if (gpio_get_level(uart->rx_pin) == 0) {
                                ESP_LOGW(TAG, "Framing error: Stop bit low");
                            }
                            
                            // 将接收到的字节放入队列
                            if (uxQueueSpacesAvailable(uart->rx_queue) > 0) {
                                xQueueSend(uart->rx_queue, &received_byte, 0);
                                // ESP_LOGD(TAG, "Soft UART RX byte: 0x%02X", received_byte); // 移除实时日志以防阻塞
                            } else {
                                // ESP_LOGW(TAG, "Soft UART RX queue full, dropped 0x%02X", received_byte);
                            }
                        }
                    } else {
                        // 无校验
                        // 检查停止位（此时处于停止位中间，应为高电平）
                        if (gpio_get_level(uart->rx_pin) == 0) {
                            // ESP_LOGW(TAG, "Framing error: Stop bit low");
                        }
                        
                        // 直接入队
                        if (uxQueueSpacesAvailable(uart->rx_queue) > 0) {
                            xQueueSend(uart->rx_queue, &received_byte, 0);
                            // ESP_LOGD(TAG, "Soft UART RX byte: 0x%02X", received_byte); // 移除实时日志以防阻塞
                        } else {
                            // ESP_LOGW(TAG, "Soft UART RX queue full, dropped 0x%02X", received_byte);
                        }
                    }
                    
                } else {
                    // ESP_LOGD(TAG, "Soft UART RX start bit false detection");
                }
            }
            // 重新启用中断，准备接收下一个起始位
            // 注意：如果当前线上还是低电平（例如Break信号），可能会立即触发还是等待下一个下降沿？
            // GPIO_INTR_NEGEDGE 是边沿触发，所以必须先变高再变低才会触发。
            // 因此是安全的。
            // gpio_intr_enable(uart->rx_pin);
        }
    }
    
    vTaskDelete(NULL);
}
// 初始化模拟串口
soft_uart_handle_t soft_uart_init() {
    soft_uart_t* uart = (soft_uart_t*)malloc(sizeof(soft_uart_t));
    if (!uart) {
        ESP_LOGE(TAG, "Failed to allocate memory for soft UART");
        return NULL;
    }

    // 初始化配置
    uart->tx_pin = RS485_TXD_PIN;
    uart->rx_pin = RS485_RXD_PIN;
    uart->baud_rate = UART_FREQ;
    uart->data_bits = RS485_DATA_8_BITS;
    uart->stop_bits = RS485_STOP_BITS_1;
    uart->parity = RS485_PARITY_DISABLE;
    uart->bit_duration_us = calculate_bit_duration(uart->baud_rate);
    uart->is_running = true;
    
    // 创建接收队列
    uart->rx_queue = xQueueCreate(1024, sizeof(uint8_t));
    if (!uart->rx_queue) {
        ESP_LOGE(TAG, "Failed to create RX queue");
        free(uart);
        return NULL;
    }

    // 创建接收信号量
    uart->rx_start_sem = xSemaphoreCreateBinary();
    if (!uart->rx_start_sem) {
        ESP_LOGE(TAG, "Failed to create RX semaphore");
        vQueueDelete(uart->rx_queue);
        free(uart);
        return NULL;
    }
    ESP_LOGI(TAG, "Soft UART RX semaphore created");
    // 初始化GPIO
    gpio_init(uart);
    ESP_LOGI(TAG, "Soft UART RX pin configured: %d", uart->rx_pin);
    // 安装 GPIO ISR 服务（如果尚未安装，忽略错误）
    gpio_install_isr_service(0);
    
    // 配置 RX 引脚中断
    gpio_set_intr_type(uart->rx_pin, GPIO_INTR_NEGEDGE);
    ESP_LOGI(TAG, "Soft UART RX pin interrupt configured: %d", uart->rx_pin);
    gpio_isr_handler_add(uart->rx_pin, rx_gpio_isr_handler, (void*)uart);
    ESP_LOGI(TAG, "Soft UART RX pin interrupt handler added: %d", uart->rx_pin);
    
    // 创建接收任务
    BaseType_t ret = xTaskCreate(
        rx_task,
        "soft_uart_rx",
        4096,
        uart,
        configMAX_PRIORITIES - 2,
        &uart->rx_task_handle
    );
    ESP_LOGI(TAG, "Soft UART RX task created: %d", uart->rx_task_handle);
    
    if (ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create RX task");
        vQueueDelete(uart->rx_queue);
        free(uart);
        return NULL;
    }
    
    ESP_LOGI(TAG, "Soft UART initialized: TX=%d, RX=%d, Baud=%d, DataBits=%d, BitDuration=%dus", 
             uart->tx_pin, uart->rx_pin, uart->baud_rate, uart->data_bits, uart->bit_duration_us);
    
    return (soft_uart_handle_t)uart;
}

// 发送单个字节
void soft_uart_write_byte(soft_uart_handle_t handle, uint8_t data) {
    soft_uart_t* uart = (soft_uart_t*)handle;
    portDISABLE_INTERRUPTS();  // 禁用中断确保时序准确
    
    // 发送起始位
    gpio_set_level(uart->tx_pin, 0);
    esp_rom_delay_us(uart->bit_duration_us);
    
    // 发送数据位
    // send_data_bits(uart, data);
    for (int i = 0; i < uart->data_bits; i++) {
        gpio_set_level(uart->tx_pin, (data >> i) & 0x01);
        esp_rom_delay_us(uart->bit_duration_us);
    }
    
    // 发送奇偶校验位（如果需要）
    if (uart->parity) {
        uint8_t parity_bit = calculate_parity(data, uart->parity == 1);
        gpio_set_level(uart->tx_pin, parity_bit);
        esp_rom_delay_us(uart->bit_duration_us);
    }
    
    // 发送停止位
    gpio_set_level(uart->tx_pin, 1);
    esp_rom_delay_us(uart->bit_duration_us * uart->stop_bits);
    
    portENABLE_INTERRUPTS();  // 重新启用中断
    
    // 字节间增加少量延时，确保接收端有足够时间处理停止位
    esp_rom_delay_us(uart->bit_duration_us); 
    
    ESP_LOGD(TAG, "Soft UART TX byte: 0x%02X", data);
}

// 发送字符串
void soft_uart_write_string(soft_uart_handle_t handle, const char* str) {
    while (*str) {
        soft_uart_write_byte(handle, *str++);
    }
}

// 发送数据缓冲
void soft_uart_write_buffer(soft_uart_handle_t handle, const uint8_t* buffer, size_t len) {
    for (size_t i = 0; i < len; i++) {
        soft_uart_write_byte(handle, buffer[i]);
    }
}

// 检查是否有数据可读
bool soft_uart_available(soft_uart_handle_t handle) {
    soft_uart_t* uart = (soft_uart_t*)handle;
    return uxQueueMessagesWaiting(uart->rx_queue) > 0;
}

// 读取单个字节
int soft_uart_read_byte(soft_uart_handle_t handle) {
    soft_uart_t* uart = (soft_uart_t*)handle;
    uint8_t data;
    
    if (xQueueReceive(uart->rx_queue, &data, 0) == pdTRUE) {
        return data;
    }
    return -1;
}

// 读取多个字节
size_t soft_uart_read_bytes(soft_uart_handle_t handle, uint8_t* buffer, size_t len, TickType_t timeout) {
    soft_uart_t* uart = (soft_uart_t*)handle;
    size_t bytes_read = 0;
    
    while (bytes_read < len) {
        if (xQueueReceive(uart->rx_queue, &buffer[bytes_read], timeout) != pdTRUE) {
            break;
        }
        bytes_read++;
        
        // 重置超时时间，只针对第一个字节等待
        // if (bytes_read == 1) {
        //     timeout = 0;  // 后续字节使用非阻塞方式
        // }
    }
    
    return bytes_read;
}

// 释放资源
void soft_uart_deinit(soft_uart_handle_t handle) {
    soft_uart_t* uart = (soft_uart_t*)handle;
    
    if (uart) {
        uart->is_running = false;
        
        // 等待接收任务结束
        if (uart->rx_task_handle) {
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        
        // 移除 ISR
        gpio_isr_handler_remove(uart->rx_pin);
        
        // 清理资源
        if (uart->rx_queue) {
            vQueueDelete(uart->rx_queue);
        }
        if (uart->rx_start_sem) {
            vSemaphoreDelete(uart->rx_start_sem);
        }
        
        free(uart);
    }
}

esp_err_t RS485_init(void)
{
    ESP_LOGI(TAG, "Initializing RS485");
    // esp_log_level_set("rs485", ESP_LOG_DEBUG);
    // Configure GPIO21 as output for DE control
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << RS485_DE_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&io_conf), TAG, "Failed to configure RS485 DE pin");
    // Set DE to 0 (receive mode)
    gpio_set_level(RS485_DE_PIN, 0);
    
    // 初始化模拟串口
    RS485_UART_NUM = soft_uart_init();
    if (!RS485_UART_NUM) {
        printf("Failed to initialize soft UART\n");
        return ESP_FAIL;
    }
    return ESP_OK;
}

bool RS485_is_initialized(void)
{
    if (((soft_uart_t*)RS485_UART_NUM) == NULL)
    {
        return false;
    }
    
    // return uart_is_driver_installed(RS485_UART_NUM);
    return ((soft_uart_t*)RS485_UART_NUM)->is_running;
}

esp_err_t RS485_set_baud(int baud)
{
    // ESP_LOGI(TAG, "Changing RS485 UART baud to %i", baud);

    // // Make sure that we are done writing before setting a new baudrate.
    // ESP_ERROR_CHECK_WITHOUT_ABORT(uart_wait_tx_done(RS485_UART_NUM, 1000 / portTICK_PERIOD_MS));

    // ESP_ERROR_CHECK_WITHOUT_ABORT(uart_set_baudrate(RS485_UART_NUM, baud));

    return ESP_OK;
}

int RS485_send(uint8_t *data, int len, bool debug)
{
    // if (debug)
    // {
    //     printf("rs485 tx: ");
    //     prettyHex((unsigned char *)data, len);
    //     printf("\n");
    // }

    // Set DE to 1 (transmit mode)
    gpio_set_level(RS485_DE_PIN, 1);

    ESP_LOGI(TAG, "RS485 TX: len=%d", len);
    ESP_LOG_BUFFER_HEX_LEVEL(TAG, data, len, ESP_LOG_INFO);

    // Send data
    soft_uart_write_buffer(RS485_UART_NUM, data, len);

    // 确保最后一位完全发送出去后再拉低 DE
    // 增加 1ms 的保护时间
    esp_rom_delay_us(1000);

    // Set DE to 0 (receive mode)
    gpio_set_level(RS485_DE_PIN, 0);
    
    return len;
}

/// @brief waits for a RS485 response from the device
/// @param buf buffer to read data into
/// @param size buffer size
/// @param timeout_ms number of ms to wait before timing out
/// @return number of bytes read, or -1 on error
int16_t RS485_rx(uint8_t *buf, uint16_t size, uint16_t timeout_ms)
{
    // Ensure DE is 0 (receive mode)
    // gpio_set_level(RS485_DE_PIN, 0);

    // int16_t bytes_read = uart_read_bytes(RS485_UART_NUM, buf, size, timeout_ms / portTICK_PERIOD_MS);
    int16_t bytes_read = soft_uart_read_bytes(RS485_UART_NUM, buf, size, pdMS_TO_TICKS(timeout_ms));
    
    if (bytes_read > 0) {
        ESP_LOGI(TAG, "RS485 RX: len=%d", bytes_read);
        ESP_LOG_BUFFER_HEX_LEVEL(TAG, buf, bytes_read, ESP_LOG_INFO);
    }
    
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

// void RS485_clear_buffer(void)
// {
//     uart_flush(RS485_UART_NUM);
// }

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
