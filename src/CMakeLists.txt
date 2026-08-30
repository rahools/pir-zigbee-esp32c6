idf_component_register(
    SRCS
        "app_main.c"
        "zigbee_app.c"
        "battery.c"
        "motion.c"
        "deep_sleep.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES nvs_flash esp_timer esp_adc driver
)
