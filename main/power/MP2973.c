#include "MP2973.h"
#include <stdio.h>
#include "esp_log.h"
#include "esp_err.h"
#include "esp_check.h"
#include <math.h>
#include "global_state.h"
#include "i2c_bitaxe.h"

static const char *TAG = "MP2973";

// Register map placeholders - update these values to match the MP2973 datasheet
#define MP2973_REG_VOUT      0x10
#define MP2973_REG_ILIMIT    0x11
#define MP2973_REG_MODE      0x12
#define MP2973_REG_IOUT      0x13

static i2c_master_dev_handle_t mp2973_i2c_handle;

// I2C address for MP2973 (provided)
#define MP2973_I2C_ADDR             0x21
#define MP2973_REG_PAGE             0x00
// Command / register codes (PMBus style commands shown in datasheet)
#define MP2973_REG_VOUT_COMMAND     0x21 // VOUT_COMMAND (Read/Write Word, ULINEAR16)
#define MP2973_REG_VOUT_MAX         0x24 // VOUT_MAX (Read/Write Word)
#define MP2973_REG_VOUT_MARGIN_HIGH 0x25 // VOUT_MARGIN_HIGH (Read/Write Word)
#define MP2973_REG_VOUT_MARGIN_LOW  0x26 // VOUT_MARGIN_LOW (Read/Write Word)
#define MP2973_REG_READ_VIN         0x88 // READ_VIN (Read Word, ULINEAR11) - input voltage
#define MP2973_REG_READ_IOUT        0x8C // READ_IOUT (Read Word, ULINEAR11) - current
#define MP2973_REG_READ_VOUT        0x8B // READ_VOUT (Read Word, ULINEAR16) - voltage
#define MP2973_REG_READ_TEMPERATURE 0x8D // READ_TEMPERATURE (Read Word, LINEAR11)
#define MP2973_REG_RESISTOR_SET_EN  0xEB // RESISTOR_SET_EN (Read/Write Byte)
#define MP2973_REG_READ_POWER  0x93 // RESISTOR_SET_EN (Read/Write Byte)
#define MP2973_REG_READ_PIN_EST_TOT 0xA1 // returns the PIN sum of rail 1 and rail 2, as calculated by the estimation method.
#define MP2973_REG_READ_PIN_SVID    0x97 // returns the PIN as reported by the SVID interface.
#define MP2973_REG_MFR_IDROOP_RESO    0xC7 // returns the PIN as reported by the SVID interface.


// Legacy board-specific scaling (kept for compatibility but we will decode
// register formats per-datasheet when available).
#define IOUT_LSB                  0.5f // Returns the sensed IOUT. 0.25A/LSB, 0.5A/LSB, or 1A/LSB.
#define VOUT_COMMAND_LSB          1.953f  // Vin per LSB (1.953mV/LSB)
#define VID_OFFSET                49.0f   // OFFSET
#define VID_STEP                  5.0f    // VID_STEP is either 5mV or 10mV, 
#define VOUT_LSB                  (1000.0/32.0f)  // Vout per LSB (3.906mV/LSB)
#define VIN_READ_LSB              31.25f  // Vin per LSB (31.25mV/LSB)
#define BITAXE_VMAX               5.3f    // Max supported voltage
#define BITAXE_VMIN               0.06f    // Min supported voltage


esp_err_t mp2973_set_voltage(float v)
{
    // make sure the requested voltage is within supported range
    if (v > BITAXE_VMAX || v < BITAXE_VMIN ) {
        ESP_LOGW(TAG, "requested vout %.3f V out of range [%.3f, %.3f]", v, BITAXE_VMIN , BITAXE_VMAX );
        return ESP_ERR_INVALID_ARG;
    }
    float vid = v * 1000.0f / VID_STEP - VID_OFFSET;
    vid = vid < 0.0f ? 0.0f : vid;
    uint16_t vid_code = (uint16_t)(vid);
    ESP_RETURN_ON_ERROR(i2c_bitaxe_register_write_byte(mp2973_i2c_handle, MP2973_REG_PAGE, 0x00), TAG, "Failed to set MP2973 page0");
    ESP_RETURN_ON_ERROR(i2c_bitaxe_register_write_word(mp2973_i2c_handle, MP2973_REG_VOUT_COMMAND, vid_code), TAG, "Failed to set MP2973 page0");
    ESP_RETURN_ON_ERROR(i2c_bitaxe_register_write_byte(mp2973_i2c_handle, MP2973_REG_PAGE, 0x01), TAG, "Failed to set MP2973 page1");
    ESP_RETURN_ON_ERROR(i2c_bitaxe_register_write_word(mp2973_i2c_handle, MP2973_REG_VOUT_COMMAND, vid_code), TAG, "Failed to set MP2973 page1");
    
    ESP_LOGI(TAG, "MP2973 VOUTSET page0=0x%04X page1=0x%04X volts=%.6f V", vid_code, vid_code, v);    
    
    return ESP_OK;
}

/**
 * @brief Read output current in milliamps using board scaling.
 *
 * This uses BITAXE_IFS (A per LSB) to convert raw DAC/IOUT code to current.
 */
float mp2973_get_vout_mv()
{
    uint8_t page0_data[2] = {0}, page1_data[2] = {0};
    ESP_RETURN_ON_ERROR(i2c_bitaxe_register_write_byte(mp2973_i2c_handle, MP2973_REG_PAGE, 0x00), TAG, "Failed to set MP2973 page0");
    ESP_RETURN_ON_ERROR(i2c_bitaxe_register_read(mp2973_i2c_handle, MP2973_REG_READ_VOUT, page0_data, 2), TAG, "Failed to read MP2973 page0");
    ESP_RETURN_ON_ERROR(i2c_bitaxe_register_write_byte(mp2973_i2c_handle, MP2973_REG_PAGE, 0x01), TAG, "Failed to set MP2973 page1");
    ESP_RETURN_ON_ERROR(i2c_bitaxe_register_read(mp2973_i2c_handle, MP2973_REG_READ_VOUT, page1_data, 2), TAG, "Failed to read MP2973 page1");
    
    uint16_t page0_code = (uint16_t)(page0_data[1] << 8 | (page0_data[0]));
    uint16_t page1_code = (uint16_t)(page1_data[1] << 8 | (page1_data[0]));
    page0_code = page0_code & 0xFFF;
    page1_code = page1_code & 0xFFF;
    uint16_t min_code = page0_code < page1_code ? page0_code : page1_code;
    float volts = ((float)min_code);  //VOUT_LSB; // convert to millivolts
    ESP_LOGI(TAG, "MP2973 VOUT page0=0x%04X page1=0x%04X volts=%.6f mV", page0_code, page1_code, volts);
    return volts; 
}

float mp2973_get_vin_mv(){
    uint8_t page0_data[2] = {0};

    ESP_RETURN_ON_ERROR(i2c_bitaxe_register_write_byte(mp2973_i2c_handle, MP2973_REG_PAGE, 0x00), TAG, "Failed to set MP2973 page1");
    ESP_RETURN_ON_ERROR(i2c_bitaxe_register_read(mp2973_i2c_handle, MP2973_REG_READ_VIN, page0_data, 2), TAG, "Failed to read MP2973 page0");
    
    uint16_t page0_code = (uint16_t)(page0_data[1] << 8 | (page0_data[0]));
    page0_code = page0_code & 0x7FF;
    float volts = ((float)page0_code) * VOUT_LSB; // convert to volts
    //ESP_LOGI(TAG, "MP2973 VIN page0=0x%04X volts=%.6f mV", page0_code, volts);
    return volts; 
}


float mp2973_get_power(){
    uint8_t page0_data[2] = {0}, page1_data[2] = {0};
    ESP_RETURN_ON_ERROR(i2c_bitaxe_register_write_byte(mp2973_i2c_handle, MP2973_REG_PAGE, 0x00), TAG, "Failed to set MP2973 page0");
    ESP_RETURN_ON_ERROR(i2c_bitaxe_register_read(mp2973_i2c_handle, MP2973_REG_READ_PIN_SVID, page0_data, 2), TAG, "Failed to read MP2973 page0");
    
    ESP_RETURN_ON_ERROR(i2c_bitaxe_register_read(mp2973_i2c_handle, MP2973_REG_MFR_IDROOP_RESO, page1_data, 2), TAG, "Failed to read MP2973 page1");
    
    uint16_t page0_code = (uint16_t)(page0_data[1] << 8 | (page0_data[0]));
    uint16_t c7_code = (uint16_t)(page1_data[1] << 8 | (page1_data[0]));
    uint16_t exponent = (page0_code >> 11) & 0x001F; // bits 15:11
    page0_code = page0_code & 0x7FF;
    float power = page0_code * powf(2.0, exponent);// Returns the sensed PIN, calculated via ISYS and the VINSEN voltage. 1W/LSB.
    ESP_LOGI(TAG, "MP2973 POWER page0=0x%04X power=%.6f W; exp=0x%04X c7_code=0x%04X", page0_code, power, exponent, c7_code);
    return power;
}
/**
 * @brief Read output current in milliamps using board scaling.
 *
 * This uses BITAXE_IFS (A per LSB) to convert raw DAC/IOUT code to current.
 */
float mp2973_read_current_ma()
{
    uint8_t page0_data[2] = {0}, page1_data[2] = {0};
    ESP_RETURN_ON_ERROR(i2c_bitaxe_register_write_byte(mp2973_i2c_handle, MP2973_REG_PAGE, 0x00), TAG, "Failed to set MP2973 page0");
    ESP_RETURN_ON_ERROR(i2c_bitaxe_register_read(mp2973_i2c_handle, MP2973_REG_READ_IOUT, page0_data, 2), TAG, "Failed to read MP2973 page0");
    ESP_RETURN_ON_ERROR(i2c_bitaxe_register_write_byte(mp2973_i2c_handle, MP2973_REG_PAGE, 0x01), TAG, "Failed to set MP2973 page1");
    ESP_RETURN_ON_ERROR(i2c_bitaxe_register_read(mp2973_i2c_handle, MP2973_REG_READ_IOUT, page1_data, 2), TAG, "Failed to read MP2973 page1");
    
    uint16_t page0_code = (uint16_t)(page0_data[1] << 8 | (page0_data[0]));
    uint16_t page1_code = (uint16_t)(page1_data[1] << 8 | (page1_data[0]));
    page0_code = page0_code & 0x7FF;
    page1_code = page1_code & 0x7FF;
    float amps = ((float)page0_code) * IOUT_LSB +((float)page1_code) * 0.25f;
    return amps * 1000.0f; // convert to milliamps
}

float mp2973_read_temperature()
{
    uint8_t page0_data[2] = {0}, page1_data[2] = {0};
    ESP_RETURN_ON_ERROR(i2c_bitaxe_register_write_byte(mp2973_i2c_handle, MP2973_REG_PAGE, 0x00), TAG, "Failed to set MP2973 page0");
    ESP_RETURN_ON_ERROR(i2c_bitaxe_register_read(mp2973_i2c_handle, MP2973_REG_READ_TEMPERATURE, page0_data, 2), TAG, "Failed to read MP2973 page0");
    ESP_RETURN_ON_ERROR(i2c_bitaxe_register_write_byte(mp2973_i2c_handle, MP2973_REG_PAGE, 0x01), TAG, "Failed to set MP2973 page1");
    ESP_RETURN_ON_ERROR(i2c_bitaxe_register_read(mp2973_i2c_handle, MP2973_REG_READ_TEMPERATURE, page1_data, 2), TAG, "Failed to read MP2973 page1");
    
    uint16_t page0_code = (uint16_t)(page0_data[1] << 8 | (page0_data[0]));
    uint16_t page1_code = (uint16_t)(page1_data[1] << 8 | (page1_data[0]));
    uint16_t max_code = page0_code > page1_code ? page0_code : page1_code;
    // Datasheet: READ_TEMPERATURE is LINEAR11 with 1 degC/LSB typical scaling.
    int16_t mant = max_code & 0x00FF; // bits 10:0

    float temp = (float)mant * 1.0f; // 1 degC/LSB
    return temp;
}

esp_err_t mp2973_init()
{

    ESP_LOGI(TAG, "Initializing the core voltage regulator");
    ESP_RETURN_ON_ERROR(i2c_bitaxe_add_device(MP2973_I2C_ADDR, &mp2973_i2c_handle, TAG), TAG, "Failed to add MP2973 I2C");

    // 1) Power-up guard (PMBus ready after AVIN UVLO + ~8 ms)
    vTaskDelay(pdMS_TO_TICKS(15));  // conservative

    // Configure mode and current limit first
    // mp2973_set_current_limit(s_cfg.current_limit_ma);

    return ESP_OK;
}


