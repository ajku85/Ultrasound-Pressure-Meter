idf_component_register(
        SRCS "sensor_acq.c"
        INCLUDE_DIRS "include"
        REQUIRES app_types esp_driver_spi freertos log
)