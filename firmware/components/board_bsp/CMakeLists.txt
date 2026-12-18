idf_component_register(
        SRCS "board_bsp.c"
        INCLUDE_DIRS "include"
        REQUIRES app_types display_ui dsp_audio_engine esp_driver_gpio esp_driver_i2c esp_driver_ledc esp_driver_spi esp_timer freertos log
)