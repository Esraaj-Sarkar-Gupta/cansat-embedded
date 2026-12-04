#pragma once

#include <stdint.h>
#include "esp_err.h"
#include "i2c_bus.h"

/* BMP280 I2C Addresses (GY-91 defaults to 0x76 when SDO is pulled low) */
#define BMP280_ADDR_LOW             0x76
#define BMP280_ADDR_HIGH            0x77

/* Registers */
#define BMP280_REG_CALIB_START      0x88
#define BMP280_REG_CHIP_ID          0xD0
#define BMP280_REG_RESET            0xE0
#define BMP280_REG_STATUS           0xF3
#define BMP280_REG_CTRL_MEAS        0xF4
#define BMP280_REG_CONFIG           0xF5
#define BMP280_REG_PRESS_MSB        0xF7

#define BMP280_CHIP_ID_VAL          0x58
#define BMP280_SOFT_RESET_VAL       0xB6

typedef struct {
    i2c_master_dev_handle_t dev;
    /* Factory calibration coefficients stored in BMP280 NVM */
    uint16_t dig_T1;
    int16_t  dig_T2;
    int16_t  dig_T3;
    uint16_t dig_P1;
    int16_t  dig_P2;
    int16_t  dig_P3;
    int16_t  dig_P4;
    int16_t  dig_P5;
    int16_t  dig_P6;
    int16_t  dig_P7;
    int16_t  dig_P8;
    int16_t  dig_P9;
    float    ref_pressure_pa;   /* Ground-level reference for relative altitude */
} bmp280_handle_t;

typedef struct {
    float    temperature_c;     /* Celsius (matches telemetry_data_t.temperature_c) */
    uint32_t pressure_pa;       /* Pascals (matches telemetry_data_t.pressure_pa) */
    float    altitude_m;        /* Meters relative to ref_pressure_pa */
} bmp280_data_t;

esp_err_t bmp280_init(bmp280_handle_t *bmp, uint8_t address);
esp_err_t bmp280_read(bmp280_handle_t *bmp, bmp280_data_t *data);
esp_err_t bmp280_zero_altitude(bmp280_handle_t *bmp);
float bmp280_pressure_to_altitude(float pressure_pa, float ref_pressure_pa);