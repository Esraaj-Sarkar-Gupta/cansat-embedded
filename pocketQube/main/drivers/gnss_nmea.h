#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "driver/uart.h"
#include "esp_err.h"

typedef struct {
    uint8_t hour;
    uint8_t min;
    uint8_t sec;
    double latitude;      /* Decimal degrees (+N, -S) */
    double longitude;     /* Decimal degrees (+E, -W) */
    float altitude_m;     /* Mean sea level altitude in meters */
    uint8_t satellites;   /* Number of satellites in use */
    uint8_t fix_quality;  /* 0 = invalid, 1 = GPS fix, 2 = DGPS */
    bool valid;           /* True when valid fix & coordinates received */
} gnss_data_t;

esp_err_t gnss_nmea_init(uart_port_t uart_num, int tx_gpio, int rx_gpio, int baud_rate);
void gnss_nmea_get(gnss_data_t *out);