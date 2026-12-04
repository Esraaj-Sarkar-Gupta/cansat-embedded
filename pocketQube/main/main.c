#include <inttypes.h>

#include "command_parser.h"
#include "esp_err.h"
#include "esp_log.h"
#include "espnow.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "led_strip.h"
#include "sensors.h"
#include "servo.h"

#include "driver/gpio.h"

#define DISCOVERY_PERIOD_MS 5000
#define LED_PULSE_MS        80
#define LED_GPIO            48
#define TELEMETRY_PERIOD_MS 250

static const char *TAG = "P2P_APP";
static led_strip_handle_t led_strip;
static command_state_t cmd_state;

static void configure_led(void)
{
    const led_strip_config_t strip_config = {
        .strip_gpio_num = LED_GPIO,
        .max_leds = 1,
        .led_model = LED_MODEL_WS2812,
        .color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB,
        .flags.invert_out = false,
    };
    const led_strip_rmt_config_t rmt_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10 * 1000 * 1000,
        .flags.with_dma = false,
    };
    ESP_ERROR_CHECK(led_strip_new_rmt_device(&strip_config, &rmt_config, &led_strip));
    ESP_ERROR_CHECK(led_strip_clear(led_strip));
}

static void pulse_led(void)
{
    ESP_ERROR_CHECK(led_strip_set_pixel(led_strip, 0, 0, 0, 32));
    ESP_ERROR_CHECK(led_strip_refresh(led_strip));
    vTaskDelay(pdMS_TO_TICKS(LED_PULSE_MS));
    ESP_ERROR_CHECK(led_strip_clear(led_strip));
}

static void process_message(const espnow_message_t *message)
{
    if (message->type != ESPNOW_MESSAGE_COMMAND) {
        return;
    }

    char reply[CMD_REPLY_SIZE];
    cmd_result_t rc = command_handle(message->text, &cmd_state, reply, sizeof(reply));
    ESP_LOGI(TAG, "Command '%s' -> '%s' (rc=%d)", message->text, reply, rc);

    esp_err_t err = espnow_send(ESPNOW_MESSAGE_RESPONSE, message->sequence, reply);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Could not queue command response: %s", esp_err_to_name(err));
    }
}

void app_main(void)
{
    
    configure_led();
    command_state_init(&cmd_state);
    ESP_ERROR_CHECK(servo_init());
    /* Initialize all sensors & spawn unified 20 Hz polling task */
    ESP_ERROR_CHECK(sensors_init());
    ESP_ERROR_CHECK(sensors_start_task());
    

    /* Initialize ESP-NOW link */
    ESP_ERROR_CHECK(espnow_init());

    uint32_t discovery_sequence = 0;
    uint32_t telemetry_sequence = 0;
    TickType_t last_discovery = 0;
    TickType_t last_telemetry = 0;

    telemetry_data_t telemetry = {0};
    sensors_status_t sensor_status = {0};

    while (true) {
        const TickType_t now = xTaskGetTickCount();

        if (now - last_discovery >= pdMS_TO_TICKS(DISCOVERY_PERIOD_MS)) {
            esp_err_t err = espnow_send(ESPNOW_MESSAGE_DISCOVERY, discovery_sequence++, "HELLO");
            if (err == ESP_OK) {
                ESP_LOGI(TAG, "Sent discovery broadcast");
                pulse_led();
            } else {
                ESP_LOGE(TAG, "Discovery broadcast failed: %s", esp_err_to_name(err));
            }
            last_discovery = now;
        }

        if (espnow_peer_available() && now - last_telemetry >= pdMS_TO_TICKS(TELEMETRY_PERIOD_MS)) {
            sensors_populate_telemetry(&telemetry, &cmd_state, &sensor_status);
            esp_err_t err = espnow_send_telemetry(&telemetry, telemetry_sequence);

            if (err == ESP_OK) {
                telemetry_sequence++;
                ESP_LOGI(TAG, "Telemetry #%" PRIu32 " sent [IMU:%d BARO:%d MAG:%d GNSS:%d]",
                         telemetry_sequence,
                         sensor_status.imu_ok, sensor_status.baro_ok,
                         sensor_status.mag_ok, sensor_status.gnss_fix);
            } else {
                ESP_LOGE(TAG, "Telemetry transmission failed: %s", esp_err_to_name(err));
            }
            last_telemetry = now;
        }

        /* Handle remote calibration command ("1,calibrate pocketcube" or "1,calibrate all") */
        if (cmd_state.pending_actions & ACTION_CALIBRATE) {
            esp_err_t cal_err = sensors_calibrate_all();
            cmd_state.pending_actions &= ~ACTION_CALIBRATE;
            espnow_send(ESPNOW_MESSAGE_RESPONSE, 0,
                        cal_err == ESP_OK ? "CAL DONE" : "ERR: calibration failed");
        }

        if (cmd_state.pending_actions & ACTION_DEPLOY_BOOM) {
            // fire boom mechanism here
            cmd_state.pending_actions &= ~ACTION_DEPLOY_BOOM;
        }

        espnow_message_t message;
        while (espnow_receive(&message, pdMS_TO_TICKS(20)) == pdPASS) {
            process_message(&message);
        }
        if (cmd_state.pending_actions & ACTION_DEPLOY_BOOM) {
            ESP_LOGI(TAG, "Deploying magnetometer boom...");
            servo_set_angle(90);                  // Adjust release angle (e.g., 90 or 180 deg) for your latch
            vTaskDelay(pdMS_TO_TICKS(600));       // Wait for GH-S37D (~0.08 s/60 deg) to finish travel
            servo_release();                      // Cut PWM idle current once unlatched
            telemetry.mech_state |= (1u << 2);    // Bit 2 = boom deployed (matches espnow.h)
            cmd_state.pending_actions &= ~ACTION_DEPLOY_BOOM;
            espnow_send(ESPNOW_MESSAGE_RESPONSE, 0, "BOOM DEPLOYED");
        }
    }
}