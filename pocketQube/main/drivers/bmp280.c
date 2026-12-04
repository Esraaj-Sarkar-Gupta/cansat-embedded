#include "bmp280.h"

#include <math.h>
#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "BMP280";

static uint16_t u16_le(const uint8_t *b)
{
    return (uint16_t)(((uint16_t)b[1] << 8) | b[0]);
}

static int16_t s16_le(const uint8_t *b)
{
    return (int16_t)u16_le(b);
}

static esp_err_t write_reg(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t val)
{
    return i2c_reg_write(dev, reg, &val, 1);
}

float bmp280_pressure_to_altitude(float pressure_pa, float ref_pressure_pa)
{
    if (pressure_pa <= 0.0f || ref_pressure_pa <= 0.0f) {
        return 0.0f;
    }
    return 44330.0f * (1.0f - powf(pressure_pa / ref_pressure_pa, 0.19029495f));
}

esp_err_t bmp280_init(bmp280_handle_t *bmp, uint8_t address)
{
    if (bmp == NULL || (address != BMP280_ADDR_LOW && address != BMP280_ADDR_HIGH)) {
        return ESP_ERR_INVALID_ARG;
    }

    memset(bmp, 0, sizeof(*bmp));
    bmp->ref_pressure_pa = 101325.0f;

    esp_err_t err = i2c_bus_add_device(address, &bmp->dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register BMP280 on I2C: %s", esp_err_to_name(err));
        return err;
    }

    uint8_t chip_id = 0;
    err = i2c_reg_read(bmp->dev, BMP280_REG_CHIP_ID, &chip_id, 1);
    if (err != ESP_OK || chip_id != BMP280_CHIP_ID_VAL) {
        ESP_LOGE(TAG, "Unexpected BMP280 chip ID: 0x%02X (err=%s)", chip_id, esp_err_to_name(err));
        return ESP_ERR_NOT_FOUND;
    }

    /* Soft reset */
    ESP_ERROR_CHECK(write_reg(bmp->dev, BMP280_REG_RESET, BMP280_SOFT_RESET_VAL));
    vTaskDelay(pdMS_TO_TICKS(10));

    /* Read 24 bytes of factory trimming parameters (0x88..0x9F) */
    uint8_t cal[24];
    ESP_ERROR_CHECK(i2c_reg_read(bmp->dev, BMP280_REG_CALIB_START, cal, sizeof(cal)));
    bmp->dig_T1 = u16_le(&cal[0]);
    bmp->dig_T2 = s16_le(&cal[2]);
    bmp->dig_T3 = s16_le(&cal[4]);
    bmp->dig_P1 = u16_le(&cal[6]);
    bmp->dig_P2 = s16_le(&cal[8]);
    bmp->dig_P3 = s16_le(&cal[10]);
    bmp->dig_P4 = s16_le(&cal[12]);
    bmp->dig_P5 = s16_le(&cal[14]);
    bmp->dig_P6 = s16_le(&cal[16]);
    bmp->dig_P7 = s16_le(&cal[18]);
    bmp->dig_P8 = s16_le(&cal[20]);
    bmp->dig_P9 = s16_le(&cal[22]);

    /* Config: t_sb = 62.5 ms (001), IIR filter = coeff 4 (010), SPI 3-wire = 0 -> 0x28 */
    ESP_ERROR_CHECK(write_reg(bmp->dev, BMP280_REG_CONFIG, 0x28));

    /* Ctrl_meas: osrs_t = x2 (010), osrs_p = x16 (101), mode = Normal (11) -> 0x57 */
    ESP_ERROR_CHECK(write_reg(bmp->dev, BMP280_REG_CTRL_MEAS, 0x57));
    vTaskDelay(pdMS_TO_TICKS(50));

    ESP_LOGI(TAG, "BMP280 initialized at 0x%02X", address);
    return ESP_OK;
}

esp_err_t bmp280_read(bmp280_handle_t *bmp, bmp280_data_t *data)
{
    if (bmp == NULL || data == NULL || bmp->dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    /* Burst-read 6 bytes: press_msb..press_xlsb (3B) + temp_msb..temp_xlsb (3B) */
    uint8_t raw[6];
    esp_err_t err = i2c_reg_read(bmp->dev, BMP280_REG_PRESS_MSB, raw, sizeof(raw));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "BMP280 read failed: %s", esp_err_to_name(err));
        return err;
    }

    int32_t adc_P = (int32_t)(((uint32_t)raw[0] << 12) | ((uint32_t)raw[1] << 4) | (raw[2] >> 4));
    int32_t adc_T = (int32_t)(((uint32_t)raw[3] << 12) | ((uint32_t)raw[4] << 4) | (raw[5] >> 4));

    /* Bosch official 32-bit integer compensation formulas */
    int32_t var1 = ((((adc_T >> 3) - ((int32_t)bmp->dig_T1 << 1))) * ((int32_t)bmp->dig_T2)) >> 11;
    int32_t var2 = (((((adc_T >> 4) - ((int32_t)bmp->dig_T1)) * ((adc_T >> 4) - ((int32_t)bmp->dig_T1))) >> 12) *
                    ((int32_t)bmp->dig_T3)) >> 14;
    int32_t t_fine = var1 + var2;
    int32_t T_x100 = (t_fine * 5 + 128) >> 8;
    data->temperature_c = (float)T_x100 / 100.0f;

    int64_t p_var1 = ((int64_t)t_fine) - 128000;
    int64_t p_var2 = p_var1 * p_var1 * (int64_t)bmp->dig_P6;
    p_var2 = p_var2 + ((p_var1 * (int64_t)bmp->dig_P5) << 17);
    p_var2 = p_var2 + (((int64_t)bmp->dig_P4) << 35);
    p_var1 = ((p_var1 * p_var1 * (int64_t)bmp->dig_P3) >> 8) + ((p_var1 * (int64_t)bmp->dig_P2) << 12);
    p_var1 = (((((int64_t)1) << 47) + p_var1)) * ((int64_t)bmp->dig_P1) >> 33;

    if (p_var1 == 0) {
        data->pressure_pa = 0;
        data->altitude_m = 0.0f;
        return ESP_ERR_INVALID_RESPONSE;
    }

    int64_t p = 1048576 - adc_P;
    p = (((p << 31) - p_var2) * 3125) / p_var1;
    p_var1 = (((int64_t)bmp->dig_P9) * (p >> 13) * (p >> 13)) >> 25;
    p_var2 = (((int64_t)bmp->dig_P8) * p) >> 19;
    p = ((p + p_var1 + p_var2) >> 8) + (((int64_t)bmp->dig_P7) << 4);

    /* p is Q24.8 fixed-point Pa -> divide by 256 for integer Pa */
    data->pressure_pa = (uint32_t)(p >> 8);
    data->altitude_m = bmp280_pressure_to_altitude((float)data->pressure_pa, bmp->ref_pressure_pa);
    return ESP_OK;
}

esp_err_t bmp280_zero_altitude(bmp280_handle_t *bmp)
{
    if (bmp == NULL) return ESP_ERR_INVALID_ARG;

    float sum = 0.0f;
    uint8_t valid = 0;
    bmp280_data_t sample;

    for (int i = 0; i < 20; i++) {
        if (bmp280_read(bmp, &sample) == ESP_OK && sample.pressure_pa > 0) {
            sum += (float)sample.pressure_pa;
            valid++;
        }
        vTaskDelay(pdMS_TO_TICKS(25));
    }

    if (valid == 0) return ESP_FAIL;
    bmp->ref_pressure_pa = sum / (float)valid;
    ESP_LOGI(TAG, "Ground reference pressure set: %.1f Pa", bmp->ref_pressure_pa);
    return ESP_OK;
}