idf_component_register(SRCS "rs485_example.c"
                    REQUIRES nvs_flash esp_driver_uart
                    REQUIRES esp_driver_gpio
                    REQUIRES esp_ws28xx
                    INCLUDE_DIRS ".")
