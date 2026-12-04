idf_component_register(SRCS "main.c" "espnow.c" "command_parser.c" "sensors.c" "drivers/i2c_bus.c" "drivers/mpu6500.c" "drivers/bmp280.c" "drivers/gnss_nmea.c" "drivers/qmc5883l.c" "drivers/servo.c"
                       INCLUDE_DIRS "." "drivers"
                       REQUIRES esp_wifi esp_netif nvs_flash esp_event led_strip esp_timer esp_driver_i2c esp_driver_uart esp_driver_ledc esp_driver_gpio)
