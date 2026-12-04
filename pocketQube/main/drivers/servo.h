#pragma once

#include <stdint.h>
#include "esp_err.h"

#define SERVO_GPIO          5       /* Signal wire GPIO (avoid 8, 9, 17, 18, 48) */
#define SERVO_MIN_PULSE_US  1000    /* 0 deg / stowed position */
#define SERVO_MAX_PULSE_US  2000    /* 180 deg / deployed position */
#define SERVO_MAX_DEG       180

esp_err_t servo_init(void);
esp_err_t servo_set_angle(uint8_t angle_deg);
esp_err_t servo_release(void);      /* Stops PWM pulses so servo doesn't buzz after deployment */