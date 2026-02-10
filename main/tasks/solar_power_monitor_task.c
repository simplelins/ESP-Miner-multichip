#include "solar_power_monitor_task.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "nvs_config.h"
#include "rs485.h"
#include "power/TPS546.h"

static const char *TAG = "solar_monitor";
#define MIN_THRESHOLD 3300  // Minimum voltage threshold for safe operation
esp_err_t init_solar_power_monitor() {
    // Check power source
    char *power_source = nvs_config_get_string(NVS_CONFIG_POWER_SOURCE);
    if (strcmp(power_source, "solar") == 0 && !RS485_is_initialized()) {
        ESP_LOGI(TAG, "Power source is solar, initializing RS485");
        if (RS485_init() != ESP_OK) {
            ESP_LOGE(TAG, "Failed to init RS485");
            return ESP_FAIL;
        }
    }
    return ESP_OK;
}

bool should_shutdown() {    
    ESP_LOGI(TAG, "Solar power insufficient, initiating shutdown sequence");
    uint16_t voltage, current=0;
    if (RS485_modbus_read_holding_registers(0x42, 0x0000, 2, &voltage) == 2) {  // 假设从机地址 1，读取电压和电流
        ESP_LOGI(TAG, "Voltage: %d, Current: %d", voltage, current);
        // 检查电量是否足够
        if (voltage < MIN_THRESHOLD)
        {
            TPS546_set_vout(0);
            return true;
        }
        return false;        
    } else {
        ESP_LOGE(TAG, "Failed to read solar power data");
        // Implement shutdown logic here
        // For example, set TPS546 output to 0 to cut power
        TPS546_set_vout(0);
        return true;
    }
    
    // Additional shutdown procedures can be added here
}

void solar_power_monitor_task(void *pvParameters) {
    // GlobalState *GLOBAL_STATE = (GlobalState *)pvParameters;
    uint8_t test_data[] = {0x55, 0xAA, 0xFF, 0x00};
    uint8_t rand_data = rand() % 256, cnt = 0;
    while (1) {
        // Check power level every 60 seconds
        vTaskDelay(1000 / portTICK_PERIOD_MS);
        cnt++;
        if (cnt > 2) {
            rand_data = (rand_data + 1) % 256;        
            RS485_send(&rand_data, 1, false);
            cnt = 0;
        }        
        // RS485_send((uint8_t *)"RS485 test send!!!!!", 20, false);
        // RS485_send(test_data, sizeof(test_data), false);
        ESP_LOGI(TAG, "Checking solar power levels...");
        uint8_t buf[100] = {0};
        int len = RS485_rx(buf, 100, 1000);
        // if (len > 0) {
            // ESP_LOGI(TAG, "Solar power check: received %d bytes", len);
            // TODO: Parse power level, check if sufficient
            // For now, assume sufficient
            // RS485_send(buf, len, false);
            // RS485_send((uint8_t *)"POWER_OK", 8, false);
        // } else {
        //     ESP_LOGE(TAG, "Solar power insufficient, shutting down");
            // Shutdown
            // if (GLOBAL_STATE->DEVICE_CONFIG.TPS546) {
            //     TPS546_set_vout(0);
            // }
            // Other shutdown logic if needed
            // esp_restart();  // Or proper shutdown
        // }
    }
}