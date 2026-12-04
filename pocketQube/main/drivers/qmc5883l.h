#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "i2c_bus.h"

/* QMC5883L Default 7-bit I2C Address */
#define QMC5883L_ADDR               0x0D

/* Registers */
#define QMC5883L_REG_DATA_X_LSB     0x00
#define QMC5883L_REG_STATUS         0x06
#define QMC5883L_REG_TEMP_LSB       0x07
#define QMC5883L_REG_CTRL_1         0x09
#define QMC5883L_REG_CTRL_2         0x0A
#define QMC5883L_REG_SET_RESET      0x0B
#define QMC5883L_REG_CHIP_ID        0x0D

#define QMC5883L_CHIP_ID_VAL        0xFF

/* Scale Factor:
 * 2 Gauss full-scale range = 12000 LSB/Gauss = 12.0 LSB/milligauss
 * 8 Gauss full-scale range =  3000 LSB/Gauss =  3.0 LSB/milligauss */
#define QMC5883L_SCALE_2G_LSB_MG    12.0f
#define QMC5883L_SCALE_8G_LSB_MG    3.0f

typedef struct {
    i2c_master_dev_handle_t dev;
    float lsb_per_mg;
    float hard_iron_offset_mg[3];   /* [X, Y, Z] bias in milligauss */
} qmc5883l_handle_t;

typedef struct {
    int16_t mag_raw[3];
    float   mag_mg[3];              /* [X, Y, Z] in milligauss (matches espnow.h) */
    float   mag_ut[3];              /* [X, Y, Z] in microtesla (1 uT = 10 mG) */
    float   heading_deg;            /* 0..360 deg tilt-uncompensated azimuth */
} qmc5883l_data_t;

esp_err_t qmc5883l_init(qmc5883l_handle_t *mag, bool high_range_8g);
esp_err_t qmc5883l_read(qmc5883l_handle_t *mag, qmc5883l_data_t *data);
void qmc5883l_set_hard_iron_offset(qmc5883l_handle_t *mag, float ox_mg, float oy_mg, float oz_mg);