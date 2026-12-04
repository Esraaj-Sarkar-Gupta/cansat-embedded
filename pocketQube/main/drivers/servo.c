#include "servo.h"
#include "driver/ledc.h"
#include "esp_log.h"

static const char *TAG = "SERVO";

#define SERVO_LEDC_TIMER    LEDC_TIMER_1
#define SERVO_LEDC_MODE     LEDC_LOW_SPEED_MODE
#define SERVO_LEDC_CHANNEL  LEDC_CHANNEL_0
#define SERVO_FREQ_HZ       50                  /* 20,000 us period */
#define SERVO_RES_BITS      LEDC_TIMER_13_BIT   /* 8192 ticks -> ~2.44 us/tick */

static uint32_t us_to_duty(uint32_t pulse_us)
{
    return (pulse_us * 8192U) / 20000U;
}

esp_err_t servo_init(void)
{
    const ledc_timer_config_t timer_cfg = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_13_BIT,
        .timer_num       = LEDC_TIMER_0,
        .freq_hz         = 50,
        .clk_cfg         = LEDC_USE_XTAL_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    const ledc_channel_config_t ch_cfg = {
        .gpio_num   = SERVO_GPIO,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = LEDC_CHANNEL_1,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = LEDC_TIMER_0,
        .duty       = us_to_duty(SERVO_MIN_PULSE_US),
        .hpoint     = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch_cfg));
    ESP_ERROR_CHECK(ledc_timer_rst(LEDC_LOW_SPEED_MODE, LEDC_TIMER_0));
    ESP_LOGI(TAG, "GH-S37D servo initialized on GPIO %d (stowed at 0 deg)", SERVO_GPIO);
    return ESP_OK;
}

esp_err_t servo_set_angle(uint8_t angle_deg)
{
    if (angle_deg > SERVO_MAX_DEG) {
        angle_deg = SERVO_MAX_DEG;
    }
    uint32_t pulse_us = SERVO_MIN_PULSE_US +
                        ((uint32_t)angle_deg * (SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US)) / SERVO_MAX_DEG;
    uint32_t duty = us_to_duty(pulse_us);

    ESP_ERROR_CHECK(ledc_set_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL, duty));
    return ledc_update_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL);
}

esp_err_t servo_release(void)
{
    ESP_ERROR_CHECK(ledc_set_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL, 0));
    return ledc_update_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL);
}