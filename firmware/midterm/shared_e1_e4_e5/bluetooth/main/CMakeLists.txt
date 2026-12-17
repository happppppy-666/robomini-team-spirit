idf_component_register(SRCS "gatts_table_creat_demo.c"
                    PRIV_REQUIRES bt nvs_flash esp_driver_uart esp_driver_gpio
                    INCLUDE_DIRS ".")
