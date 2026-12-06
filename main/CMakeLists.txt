idf_component_register(SRCS "main_screen.c" "conf_screen.c" "gauge_screen.c" "main.c" "counter.c"
                    INCLUDE_DIRS "."
                    REQUIRES
                        esp_driver_gpio
                        esp_driver_ledc
                        esp_driver_uart
                        esp_driver_i2c
                        esp_driver_pcnt
                        esp_driver_rmt
                        esp_lcd
                        esp_timer
                        nvs_flash)
