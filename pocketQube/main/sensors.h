#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "command_parser.h"
#include "esp_err.h"
#include "espnow.h"

/* Unified sensor polling rate (50 ms = 20 Hz, 5x faster than 4 Hz telemetry TX) */
#define SENSORS_SAMPLE_PERIOD_MS    50

/* GNSS UART configuration (Foxeer M10Q) */
#define SENSORS_GNSS_UART_NUM       UART_NUM_1
#define SENSORS_GNSS_TX_GPIO        17  /* Connect to Foxeer M10Q RX */
#define SENSORS_GNSS_RX_GPIO        18  /* Connect to Foxeer M10Q TX */
#define SENSORS_GNSS_BAUD_RATE      115200

typedef struct {
    bool imu_ok;
    bool baro_ok;
    bool mag_ok;
    bool gnss_fix;
} sensors_status_t;

/* Initializes I2C bus, MPU-6500, BMP280, QMC5883L, and Foxeer M10Q GNSS,
 * calibrates stationary IMU offsets, and zeroes ground altitude. */
esp_err_t sensors_init(void);

/* Spawns the synchronized FreeRTOS task that polls all sensors at SENSORS_SAMPLE_PERIOD_MS. */
esp_err_t sensors_start_task(void);

/* Re-calibrates stationary IMU biases and zeroes launch-pad barometric altitude
 * (called when "calibrate pocketcube" or "calibrate all" arrives). */
esp_err_t sensors_calibrate_all(void);

/* Thread-safe copy of the latest sensor snapshot into telemetry_data_t,
 * handling OP_MODE_SIM pressure override automatically. */
void sensors_populate_telemetry(telemetry_data_t *t, const command_state_t *cmd, sensors_status_t *status_out);