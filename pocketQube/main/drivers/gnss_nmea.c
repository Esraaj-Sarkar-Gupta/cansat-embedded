#include "gnss_nmea.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "GNSS_NMEA";
static uart_port_t s_uart = UART_NUM_1;
static SemaphoreHandle_t s_mutex;
static gnss_data_t s_latest;

static bool verify_nmea_checksum(const char *sentence)
{
    if (!sentence || sentence[0] != '$') return false;
    const char *star = strchr(sentence, '*');
    if (!star || strlen(star) < 3) return false;

    uint8_t calc = 0;
    for (const char *p = sentence + 1; p < star; p++) {
        calc ^= (uint8_t)(*p);
    }
    uint8_t expected = (uint8_t)strtoul(star + 1, NULL, 16);
    return calc == expected;
}

/* Converts NMEA ddmm.mmmm (lat) or dddmm.mmmm (lon) to decimal degrees */
static double nmea_coord_to_deg(const char *val, char hemi)
{
    if (!val || !*val) return 0.0;
    double raw = strtod(val, NULL);
    int deg = (int)(raw / 100.0);
    double minutes = raw - (deg * 100.0);
    double dec = (double)deg + (minutes / 60.0);
    if (hemi == 'S' || hemi == 'W') dec = -dec;
    return dec;
}

static void parse_utc_time(const char *hhmmss, gnss_data_t *d)
{
    if (!hhmmss || strlen(hhmmss) < 6) return;
    char buf[3] = {0};
    memcpy(buf, hhmmss + 0, 2); d->hour = (uint8_t)atoi(buf);
    memcpy(buf, hhmmss + 2, 2); d->min  = (uint8_t)atoi(buf);
    memcpy(buf, hhmmss + 4, 2); d->sec  = (uint8_t)atoi(buf);
}

/* Split comma-separated fields in place (preserves empty fields) */
static int split_csv(char *line, char *fields[], int max_fields)
{
    int count = 0;
    char *p = line;
    while (count < max_fields) {
        fields[count++] = p;
        char *comma = strchr(p, ',');
        if (!comma) break;
        *comma = '\0';
        p = comma + 1;
    }
    return count;
}

static void parse_nmea_line(char *line)
{
    if (!verify_nmea_checksum(line)) return;

    char *star = strchr(line, '*');
    if (star) *star = '\0';

    char *f[20] = {0};
    int n = split_csv(line, f, 20);
    if (n < 6) return;

    /* $GNGGA / $GPGGA: [1]=UTC, [2]=Lat, [3]=N/S, [4]=Lon, [5]=E/W, [6]=Fix, [7]=Sats, [9]=Alt */
    if (strcmp(f[0] + 3, "GGA") == 0 && n >= 10) {
        xSemaphoreTake(s_mutex, portMAX_DELAY);
        parse_utc_time(f[1], &s_latest);
        s_latest.fix_quality = (uint8_t)atoi(f[6]);
        s_latest.satellites  = (uint8_t)atoi(f[7]);
        if (s_latest.fix_quality > 0 && *f[2] && *f[4]) {
            s_latest.latitude   = nmea_coord_to_deg(f[2], f[3][0]);
            s_latest.longitude  = nmea_coord_to_deg(f[4], f[5][0]);
            s_latest.altitude_m = strtof(f[9], NULL);
            s_latest.valid      = true;
        } else {
            s_latest.valid = false;
        }
        xSemaphoreGive(s_mutex);
    }
    /* $GNRMC / $GPRMC: [1]=UTC, [2]=Status (A=active, V=void), [3]=Lat, [4]=N/S, [5]=Lon, [6]=E/W */
    else if (strcmp(f[0] + 3, "RMC") == 0 && n >= 7) {
        xSemaphoreTake(s_mutex, portMAX_DELAY);
        parse_utc_time(f[1], &s_latest);
        if (f[2][0] == 'A' && *f[3] && *f[5]) {
            s_latest.latitude  = nmea_coord_to_deg(f[3], f[4][0]);
            s_latest.longitude = nmea_coord_to_deg(f[5], f[6][0]);
            s_latest.valid     = true;
        }
        xSemaphoreGive(s_mutex);
    }
}

static void gnss_rx_task(void *arg)
{
    (void)arg;
    const int bauds[] = {115200, 38400, 9600, 57600};
    int baud_idx = 0;
    uint32_t valid_sentences = 0;
    uint32_t bytes_seen = 0;
    TickType_t last_switch = xTaskGetTickCount();

    char line[128];
    size_t idx = 0;
    uint8_t ch;

    while (true) {
        int len = uart_read_bytes(s_uart, &ch, 1, pdMS_TO_TICKS(100));

        if (len > 0) {
            bytes_seen++;
            if (ch == '$') {
                idx = 0;
                line[idx++] = '$';
            } else if (ch == '\r' || ch == '\n') {
                if (idx > 6) {
                    line[idx] = '\0';
                    if (verify_nmea_checksum(line)) {
                        if (valid_sentences == 0) {
                            ESP_LOGI(TAG, "Locked onto valid NMEA at %d baud: %s", bauds[baud_idx], line);
                        }
                        valid_sentences++;
                    }
                    parse_nmea_line(line);
                }
                idx = 0;
            } else if (idx > 0 && idx + 1 < sizeof(line)) {
                line[idx++] = (char)ch;
            } else {
                idx = 0;
            }
        }

        /* If no valid NMEA sentence received after 3 seconds, report status & try next baud rate */
        if (valid_sentences == 0 && (xTaskGetTickCount() - last_switch) >= pdMS_TO_TICKS(3000)) {
            if (bytes_seen == 0) {
                ESP_LOGW(TAG, "0 bytes received on UART%d (check 5V power & GPS TX -> ESP RX GPIO)", s_uart);
            } else {
                baud_idx = (baud_idx + 1) % 4;
                uart_set_baudrate(s_uart, bauds[baud_idx]);
                ESP_LOGW(TAG, "Received %lu non-NMEA bytes; switching UART%d to %d baud",
                         (unsigned long)bytes_seen, s_uart, bauds[baud_idx]);
                bytes_seen = 0;
            }
            last_switch = xTaskGetTickCount();
        }
    }
}
esp_err_t gnss_nmea_init(uart_port_t uart_num, int tx_gpio, int rx_gpio, int baud_rate)
{
    s_uart = uart_num;
    s_mutex = xSemaphoreCreateMutex();
    if (!s_mutex) return ESP_ERR_NO_MEM;

    const uart_config_t cfg = {
        .baud_rate = baud_rate,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(s_uart, 1024, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(s_uart, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(s_uart, tx_gpio, rx_gpio, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    xTaskCreate(gnss_rx_task, "gnss_nmea", 3072, NULL, 4, NULL);
    ESP_LOGI(TAG, "Foxeer M10Q NMEA parser started on UART%d @ %d baud", s_uart, baud_rate);
    return ESP_OK;
}

void gnss_nmea_get(gnss_data_t *out)
{
    if (!out || !s_mutex) return;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    *out = s_latest;
    xSemaphoreGive(s_mutex);
}