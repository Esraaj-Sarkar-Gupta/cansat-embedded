#include "sensors.h"

#include <stdio.h>
#include <string.h>

#include "bmp280.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "gnss_nmea.h"
#include "i2c_bus.h"
#include "mpu6500.h"
#include "qmc5883l.h"

static const char *TAG = "SENSORS";

/* EMA smoothing factors at 20 Hz (50 ms poll period) */
#define EMA_ALPHA_IMU   0.25f   /* ~1.0 Hz cutoff: smooths high-freq vibration */
#define EMA_ALPHA_BARO  0.15f   /* ~0.55 Hz cutoff: suppresses 1 Pa alt stair-steps */
#define EMA_ALPHA_MAG   0.25f   /* ~1.0 Hz cutoff: smooths magnetic jitter */
/* Hardware handles */
static i2c_master_dev_handle_t s_mpu_dev;
static bmp280_handle_t s_bmp;
static qmc5883l_handle_t s_mag;

/* Shared latest readings protected by mutex */
typedef struct {
    mpu6500_data_t  imu;
    bmp280_data_t   baro;
    qmc5883l_data_t mag;
    gnss_data_t     gnss;
    sensors_status_t status;
} sensor_snapshot_t;

static SemaphoreHandle_t s_data_mutex;
static SemaphoreHandle_t s_i2c_lock;
static sensor_snapshot_t s_latest;

static void sensors_poll_task(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(SENSORS_SAMPLE_PERIOD_MS);

    mpu6500_data_t  imu_local  = {0};
    bmp280_data_t   baro_local = {0};
    qmc5883l_data_t mag_local  = {0};
    gnss_data_t     gnss_local = {0};

    bool imu_seeded  = false;
    bool baro_seeded = false;
    bool mag_seeded  = false;

    while (true) {
        /* 1. Poll all I2C sensors (MPU-6500, BMP280, QMC5883L) in one synchronized pass */
        xSemaphoreTake(s_i2c_lock, portMAX_DELAY);
        bool imu_ok  = (mpu6500_read(s_mpu_dev, &imu_local) == ESP_OK);
        bool baro_ok = (bmp280_read(&s_bmp, &baro_local) == ESP_OK);
        bool mag_ok  = (qmc5883l_read(&s_mag, &mag_local) == ESP_OK);
        xSemaphoreGive(s_i2c_lock);

        /* 2. Grab latest GNSS snapshot from background UART parser */
        gnss_nmea_get(&gnss_local);

        /* 3. Apply EMA low-pass filter & commit unified snapshot atomically */
        xSemaphoreTake(s_data_mutex, portMAX_DELAY);

        if (imu_ok) {
            if (!imu_seeded) {
                s_latest.imu = imu_local;
                imu_seeded = true;
            } else {
                for (int i = 0; i < 3; i++) {
                    s_latest.imu.accel_m_s2[i] = EMA_ALPHA_IMU * imu_local.accel_m_s2[i]
                                               + (1.0f - EMA_ALPHA_IMU) * s_latest.imu.accel_m_s2[i];
                    s_latest.imu.gyro_dps[i]   = EMA_ALPHA_IMU * imu_local.gyro_dps[i]
                                               + (1.0f - EMA_ALPHA_IMU) * s_latest.imu.gyro_dps[i];
                }
                s_latest.imu.temperature_c = EMA_ALPHA_IMU * imu_local.temperature_c
                                           + (1.0f - EMA_ALPHA_IMU) * s_latest.imu.temperature_c;
            }
        }

        if (baro_ok) {
            if (!baro_seeded) {
                s_latest.baro = baro_local;
                baro_seeded = true;
            } else {
                s_latest.baro.altitude_m    = EMA_ALPHA_BARO * baro_local.altitude_m
                                            + (1.0f - EMA_ALPHA_BARO) * s_latest.baro.altitude_m;
                s_latest.baro.temperature_c = EMA_ALPHA_BARO * baro_local.temperature_c
                                            + (1.0f - EMA_ALPHA_BARO) * s_latest.baro.temperature_c;
                s_latest.baro.pressure_pa   = (uint32_t)(EMA_ALPHA_BARO * (float)baro_local.pressure_pa
                                            + (1.0f - EMA_ALPHA_BARO) * (float)s_latest.baro.pressure_pa + 0.5f);
            }
        }

        if (mag_ok) {
            if (!mag_seeded) {
                s_latest.mag = mag_local;
                mag_seeded = true;
            } else {
                for (int i = 0; i < 3; i++) {
                    s_latest.mag.mag_mg[i] = EMA_ALPHA_MAG * mag_local.mag_mg[i]
                                           + (1.0f - EMA_ALPHA_MAG) * s_latest.mag.mag_mg[i];
                    s_latest.mag.mag_ut[i] = s_latest.mag.mag_mg[i] * 0.1f;
                }
            }
        }

        s_latest.gnss = gnss_local;
        s_latest.status.imu_ok   = imu_ok;
        s_latest.status.baro_ok  = baro_ok;
        s_latest.status.mag_ok   = mag_ok;
        s_latest.status.gnss_fix = gnss_local.valid;

        xSemaphoreGive(s_data_mutex);

        vTaskDelayUntil(&last_wake, period);
    }
}

esp_err_t sensors_init(void)
{
    s_data_mutex = xSemaphoreCreateMutex();
    s_i2c_lock   = xSemaphoreCreateMutex();
    if (!s_data_mutex || !s_i2c_lock) {
        return ESP_ERR_NO_MEM;
    }

    /* 1. Initialize shared I2C master bus (GPIO8 SDA, GPIO9 SCL) */
    ESP_ERROR_CHECK(i2c_bus_init());

    /* 2. Initialize MPU-6500 (0x68) & calibrate stationary gyro/accel bias */
    ESP_ERROR_CHECK(mpu6500_init(&s_mpu_dev, MPU6500_ADDR_LOW));
    ESP_ERROR_CHECK(mpu6500_calibrate(s_mpu_dev, 100));

    /* 3. Initialize BMP280 (try 0x76 first, fall back to 0x77) & zero ground altitude */
    if (bmp280_init(&s_bmp, BMP280_ADDR_LOW) != ESP_OK) {
        ESP_LOGW(TAG, "BMP280 not at 0x76, trying 0x77...");
        ESP_ERROR_CHECK(bmp280_init(&s_bmp, BMP280_ADDR_HIGH));
    }
    ESP_ERROR_CHECK(bmp280_zero_altitude(&s_bmp));

    /* 4. Initialize QMC5883L Magnetometer (0x0D, +-2G range) */
    ESP_ERROR_CHECK(qmc5883l_init(&s_mag, false));

    /* 5. Initialize Foxeer M10Q GNSS UART parser */
    ESP_ERROR_CHECK(gnss_nmea_init(SENSORS_GNSS_UART_NUM,
                                   SENSORS_GNSS_TX_GPIO,
                                   SENSORS_GNSS_RX_GPIO,
                                   SENSORS_GNSS_BAUD_RATE));

    ESP_LOGI(TAG, "All sensors initialized (poll period: %d ms)", SENSORS_SAMPLE_PERIOD_MS);
    return ESP_OK;
}

esp_err_t sensors_start_task(void)
{
    BaseType_t rc = xTaskCreate(sensors_poll_task, "sensors_poll", 4096, NULL, 5, NULL);
    return (rc == pdPASS) ? ESP_OK : ESP_ERR_NO_MEM;
}

esp_err_t sensors_calibrate_all(void)
{
    xSemaphoreTake(s_i2c_lock, portMAX_DELAY);
    esp_err_t err1 = mpu6500_calibrate(s_mpu_dev, 100);
    esp_err_t err2 = bmp280_zero_altitude(&s_bmp);
    xSemaphoreGive(s_i2c_lock);

    return (err1 == ESP_OK && err2 == ESP_OK) ? ESP_OK : ESP_FAIL;
}

void sensors_populate_telemetry(telemetry_data_t *t, const command_state_t *cmd, sensors_status_t *status_out)
{
    if (!t || !cmd) return;

    /* Command & mission metadata */
    t->op_mode      = cmd->op_mode;
    t->cmd_count    = cmd->count;
    snprintf(t->cmd_echo, sizeof(t->cmd_echo), "%s", cmd->echo);
    t->timestamp_ms = (uint32_t)(esp_timer_get_time() / 1000);

    /* Copy latest sensor snapshot under mutex */
    xSemaphoreTake(s_data_mutex, portMAX_DELAY);
    sensor_snapshot_t snap = s_latest;
    xSemaphoreGive(s_data_mutex);

    if (status_out) {
        *status_out = snap.status;
    }

    /* Barometer & Temperature (respecting SIMP pressure override in OP_MODE_SIM) */
    t->temperature_c = snap.baro.temperature_c;
    if (cmd->op_mode == OP_MODE_SIM && cmd->sim_pressure_valid) {
        t->pressure_pa = cmd->sim_pressure_pa;
        t->altitude_m  = bmp280_pressure_to_altitude((float)t->pressure_pa, s_bmp.ref_pressure_pa);
    } else {
        t->pressure_pa = snap.baro.pressure_pa;
        t->altitude_m  = snap.baro.altitude_m;
    }

    /* IMU (m/s^2 and deg/s) */
    t->imu_ax = snap.imu.accel_m_s2[0];
    t->imu_ay = snap.imu.accel_m_s2[1];
    t->imu_az = snap.imu.accel_m_s2[2];
    t->imu_gx = snap.imu.gyro_dps[0];
    t->imu_gy = snap.imu.gyro_dps[1];
    t->imu_gz = snap.imu.gyro_dps[2];

    /* Magnetometer (mG) */
    t->mag_x = snap.mag.mag_mg[0];
    t->mag_y = snap.mag.mag_mg[1];
    t->mag_z = snap.mag.mag_mg[2];

    /* GNSS */
    t->gnss_hour  = snap.gnss.hour;
    t->gnss_min   = snap.gnss.min;
    t->gnss_sec   = snap.gnss.sec;
    t->gnss_alt_m = snap.gnss.altitude_m;
    t->gps_lat    = snap.gnss.latitude;
    t->gps_long   = snap.gnss.longitude;
    t->gnss_sats  = snap.gnss.satellites;
}