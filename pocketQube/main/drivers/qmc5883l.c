#include "qmc5883l.h"

#include <math.h>
#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "QMC5883L";
#define PI_F 3.14159265358979323846f

static int16_t combine_le16(uint8_t low, uint8_t high)
{
    return (int16_t)(((uint16_t)high << 8) | low);
}

static esp_err_t write_reg(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t val)
{
    return i2c_reg_write(dev, reg, &val, 1);
}

esp_err_t qmc5883l_init(qmc5883l_handle_t *mag, bool high_range_8g)
{
    if (mag == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    memset(mag, 0, sizeof(*mag));
    mag->lsb_per_mg = high_range_8g ? QMC5883L_SCALE_8G_LSB_MG : QMC5883L_SCALE_2G_LSB_MG;

    esp_err_t err = i2c_bus_add_device(QMC5883L_ADDR, &mag->dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register QMC5883L on I2C: %s", esp_err_to_name(err));
        return err;
    }

    uint8_t chip_id = 0;
    err = i2c_reg_read(mag->dev, QMC5883L_REG_CHIP_ID, &chip_id, 1);
    if (err != ESP_OK || chip_id != QMC5883L_CHIP_ID_VAL) {
        ESP_LOGE(TAG, "Unexpected QMC5883L chip ID: 0x%02X (err=%s)", chip_id, esp_err_to_name(err));
        return ESP_ERR_NOT_FOUND;
    }

    /* Soft reset via CTRL_2 (bit 7 = SOFT_RST) */
    ESP_ERROR_CHECK(write_reg(mag->dev, QMC5883L_REG_CTRL_2, 0x80));
    vTaskDelay(pdMS_TO_TICKS(10));

    /* Recommended Set/Reset period register value from QMC5883L datasheet */
    ESP_ERROR_CHECK(write_reg(mag->dev, QMC5883L_REG_SET_RESET, 0x01));

    /* CTRL_1:
     * OSR = 512 (00), RNG = 2G (00) or 8G (01), ODR = 100 Hz (10), MODE = Continuous (01)
     * -> 0x09 (2G) or 0x19 (8G) */
    uint8_t ctrl1 = high_range_8g ? 0x19 : 0x09;
    ESP_ERROR_CHECK(write_reg(mag->dev, QMC5883L_REG_CTRL_1, ctrl1));
    vTaskDelay(pdMS_TO_TICKS(10));

    ESP_LOGI(TAG, "QMC5883L initialized at 0x%02X (range=%s)",
             QMC5883L_ADDR, high_range_8g ? "+-8G" : "+-2G");
    return ESP_OK;
}

esp_err_t qmc5883l_read(qmc5883l_handle_t *mag, qmc5883l_data_t *data)
{
    if (mag == NULL || data == NULL || mag->dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    /* Read status register (0x06): bit 0 = DRDY, bit 1 = OVL (overflow) */
    uint8_t status = 0;
    esp_err_t err = i2c_reg_read(mag->dev, QMC5883L_REG_STATUS, &status, 1);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Status read failed: %s", esp_err_to_name(err));
        return err;
    }
    if (status & 0x02) {
        ESP_LOGW(TAG, "Magnetic overflow (try initializing with high_range_8g = true)");
        return ESP_ERR_INVALID_RESPONSE;
    }

    /* Burst-read 6 bytes: X_LSB, X_MSB, Y_LSB, Y_MSB, Z_LSB, Z_MSB */
    uint8_t buf[6];
    err = i2c_reg_read(mag->dev, QMC5883L_REG_DATA_X_LSB, buf, sizeof(buf));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Data read failed: %s", esp_err_to_name(err));
        return err;
    }

    for (int i = 0; i < 3; i++) {
        data->mag_raw[i] = combine_le16(buf[i * 2], buf[i * 2 + 1]);
        data->mag_mg[i]  = ((float)data->mag_raw[i] / mag->lsb_per_mg) - mag->hard_iron_offset_mg[i];
        data->mag_ut[i]  = data->mag_mg[i] * 0.1f;
    }

    /* Matches main_2.c heading convention: atan2f(-mag_y, mag_x) */
    float heading = atan2f(-data->mag_mg[1], data->mag_mg[0]) * (180.0f / PI_F);
    if (heading < 0.0f) {
        heading += 360.0f;
    }
    data->heading_deg = heading;

    return ESP_OK;
}

void qmc5883l_set_hard_iron_offset(qmc5883l_handle_t *mag, float ox_mg, float oy_mg, float oz_mg)
{
    if (mag == NULL) return;
    mag->hard_iron_offset_mg[0] = ox_mg;
    mag->hard_iron_offset_mg[1] = oy_mg;
    mag->hard_iron_offset_mg[2] = oz_mg;
}