idf_component_register(
    SRCS
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_driver_gpio esp_driver_ledc driver freertos log esp_timer
)