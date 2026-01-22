idf_component_register(SRCS "esp_ws28xx.c"
                    REQUIRES esp_driver_gpio
                    REQUIRES esp_driver_spi
                    INCLUDE_DIRS ".")
