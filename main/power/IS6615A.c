#include <stdio.h>
#include <math.h>
#include "esp_log.h"

#include "i2c_bitaxe.h"
#include "IS6615A.h"

// IS6615A+ -- Adjustable current DAC
// I2C address and register map (from datasheet)
#define IS6615A_SENSOR_ADDR 0x42 // Slave address of the IS6615A

// Command / register codes (PMBus style commands shown in datasheet)
#define IS6615A_REG_VOUT_COMMAND    0x21 // VOUT_COMMAND (Read/Write Word, ULINEAR16)
#define IS6615A_REG_VOUT_MAX        0x24 // VOUT_MAX (Read/Write Word)
#define IS6615A_REG_VOUT_MARGIN_HIGH 0x25 // VOUT_MARGIN_HIGH (Read/Write Word)
#define IS6615A_REG_VOUT_MARGIN_LOW  0x26 // VOUT_MARGIN_LOW (Read/Write Word)
#define IS6615A_REG_READ_VIN        0x88 // READ_VIN (Read Word, ULINEAR11) - input voltage
#define IS6615A_REG_READ_IOUT       0x8C // READ_IOUT (Read Word, ULINEAR11) - current
#define IS6615A_REG_READ_VOUT       0x8B // READ_VOUT (Read Word, ULINEAR16) - voltage
#define IS6615A_REG_READ_TEMPERATURE 0x8D // READ_TEMPERATURE (Read Word, LINEAR11)
#define IS6615A_REG_RESISTOR_SET_EN 0xEB // RESISTOR_SET_EN (Read/Write Byte)

// Legacy board-specific scaling (kept for compatibility but we will decode
// register formats per-datasheet when available).
#define IOUT_LSB                  0.0625f // 0.0625A/LSB
#define VOUT_COMMAND_LSB          1.953f  // Vin per LSB (1.953mV/LSB)
#define VOUT_LSB                  3.906f  // Vout per LSB (3.906mV/LSB)
#define VIN_READ_LSB              31.25f  // Vin per LSB (31.25mV/LSB)
#define BITAXE_VMAX               1.3f    // Max supported voltage
#define BITAXE_VMIN               0.00f    // Min supported voltage
static const char *TAG = "IS6615A";

static i2c_master_dev_handle_t IS6615A_dev_handle;

/**
 * @brief Initialize the IS6615A+ sensor.
 *
 * @return esp_err_t ESP_OK on success, or an error code on failure.
 */
esp_err_t IS6615A_init(void)
{
    ESP_LOGI(TAG, "Initializing the core voltage regulator");
    ESP_RETURN_ON_ERROR(i2c_bitaxe_add_device(IS6615A_SENSOR_ADDR, &IS6615A_dev_handle, TAG), TAG, "Failed to add IS6615A I2C");

    return i2c_bitaxe_register_write_byte(IS6615A_dev_handle, IS6615A_REG_RESISTOR_SET_EN, 0x06);
}


esp_err_t IS6615A_set_voltage(float vout)
{
    uint16_t reg;

    // make sure the requested voltage is within supported range
    if (vout > BITAXE_VMAX || vout < BITAXE_VMIN) {
        ESP_LOGW(TAG, "requested vout %.3f V out of range [%.3f, %.3f]", vout, BITAXE_VMIN, BITAXE_VMAX);
        return ESP_ERR_INVALID_ARG;
    }

    // Convert voltage (V) to register LSB count. VOUT_LSB is in mV per LSB.
    // reg = ceil( vout[V] * 1000[mV/V] / VOUT_LSB[mV/LSB] )
    float steps = (vout * 1000.0f) / VOUT_COMMAND_LSB;
    reg = (uint16_t)ceilf(steps);

    float steps_up = (vout * 1000.0f) / VOUT_COMMAND_LSB*1.05; // 5% overshoot to ensure margin
    float steps_down = (vout * 1000.0f) / VOUT_COMMAND_LSB*0.95; // 5% undershoot to ensure margin

    ESP_RETURN_ON_ERROR(i2c_bitaxe_register_write_word(IS6615A_dev_handle, IS6615A_REG_VOUT_COMMAND, reg), TAG, "IS6615A write voltage failed!");
    
    reg = (uint16_t)ceilf(steps_up);
    ESP_RETURN_ON_ERROR(i2c_bitaxe_register_write_word(IS6615A_dev_handle, IS6615A_REG_VOUT_MARGIN_HIGH, reg), TAG, "IS6615A write voltage up failed!");
    
    reg = (uint16_t)ceilf(steps_down);
    ESP_RETURN_ON_ERROR(i2c_bitaxe_register_write_word(IS6615A_dev_handle, IS6615A_REG_VOUT_MARGIN_LOW, reg), TAG, "IS6615A write voltage down failed!");
    return ESP_OK;
}
float IS6615A_get_vin_mv(){
    uint8_t data[2] = {0};
    esp_err_t err = i2c_bitaxe_register_read(IS6615A_dev_handle, IS6615A_REG_READ_VIN, data, 2);
    if (err != ESP_OK) return err;
    uint16_t code = (uint16_t)(data[1] << 8 | (data[0]));    
    code = code & 0x07FF; // mask to 11-bit mantissa    

    float volts = ((float)code) * VIN_READ_LSB;
    return volts; // return in millivolts (VIN_READ_LSB is in millivolts per LSB)
}

/**
 * @brief Read output current in milliamps using board scaling.
 *
 * This uses BITAXE_IFS (A per LSB) to convert raw DAC/IOUT code to current.
 */
float IS6615A_read_current_ma()
{
    uint8_t data[2] = {0};
    esp_err_t err = i2c_bitaxe_register_read(IS6615A_dev_handle, IS6615A_REG_READ_IOUT, data, 2);
    if (err != ESP_OK) return err;
    uint16_t code = (uint16_t)(data[1] << 8 | (data[0]));
    code = code & 0x07FF; // mask to 11-bit mantissa
    float amps = ((float)code) * IOUT_LSB;
    return amps * 1000.0f; // convert to milliamps
}

/**
 * @brief Read output current in milliamps using board scaling.
 *
 * This uses BITAXE_IFS (A per LSB) to convert raw DAC/IOUT code to current.
 */
float IS6615A_read_vout_mv()
{
    uint8_t data[2] = {0};
    esp_err_t err = i2c_bitaxe_register_read(IS6615A_dev_handle, IS6615A_REG_READ_VOUT, data, 2);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Could not read IS6615A_REG_READ_VOUT");
        return 0.0f;
    }
    uint16_t code = (uint16_t)(data[1] << 8 | (data[0]));
    float volts = ((float)code) * VOUT_LSB / 2 ; // convert to millivolts
    // ESP_LOGI(TAG, "IS6615A VOUT (raw)=0x%04X volts=%.6f mV", code, volts);
    // {
    //     i2c_bitaxe_register_read(IS6615A_dev_handle, 0x29, data, 2);
    //     uint16_t scale = (uint16_t)(data[1] << 8 | (data[0]));    
    //     scale = scale & 0x07FF; // mask to 11-bit mantissa    
    //     ESP_LOGI(TAG, "IS6615A VOUT scale (raw)=0x%04X ", scale);
    // }
    return volts; 
}

float IS6615A_read_temperature()
{
    uint8_t data[2] = {0};
    esp_err_t err = i2c_bitaxe_register_read(IS6615A_dev_handle, IS6615A_REG_READ_TEMPERATURE, data, 2);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Could not read IS6615A_REG_READ_TEMPERATURE");
        return -1.0f;
    }
    uint16_t raw = (uint16_t)(data[1]<< 8 | (data[0] ));
    // Datasheet: READ_TEMPERATURE is LINEAR11 with 1 degC/LSB typical scaling.
    int16_t mant = raw & 0x07FF; // bits 10:0
    if (mant & 0x0400) {
        mant |= 0xF800; // sign-extend 11-bit negative value to 16-bit
    }
    float temp = (float)mant;
    return temp;
}

esp_err_t IS6615A_test(void)
{
    /* Read the IOUT register (word) low byte for a quick test */
    uint8_t buf[2] = {0};
    ESP_RETURN_ON_ERROR(i2c_bitaxe_register_read(IS6615A_dev_handle, IS6615A_REG_READ_IOUT, buf, 2), TAG, "Failed to read IS6615A IOUT register");
    uint16_t code = (uint16_t)(buf[1] << 8 | (buf[0]));
    code = code & 0x07FF; // mask to 11-bit mantissa
    float amps = ((float)code) * IOUT_LSB;
    ESP_LOGI(TAG, "IS6615A IOUT (raw)=0x%04X amps=%.6f A (%.2f mA)", code, amps, amps * 1000.0f);
    /* attempt temperature read if present */
    uint8_t tbuf[2] = {0};
    if (i2c_bitaxe_register_read(IS6615A_dev_handle, IS6615A_REG_READ_TEMPERATURE, tbuf, 2) == ESP_OK) {
        uint16_t raw = (uint16_t)(tbuf[1] << 8 | (tbuf[0]));
        // Datasheet: READ_TEMPERATURE is LINEAR11 with 1 degC/LSB typical scaling.
        int16_t mant = raw & 0x07FF; // bits 10:0
        if (mant & 0x0400) {
            mant |= 0xF800; // sign-extend 11-bit negative value to 16-bit
        }
        float t = (float)mant;
        ESP_LOGI(TAG, "IS6615A TEMP (raw)=0x%04X temp=%.2f C", raw, t);
    }
    return ESP_OK;
}
