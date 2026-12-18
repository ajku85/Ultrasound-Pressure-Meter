idf_component_register(
        SRCS "app_controller.c"
        INCLUDE_DIRS "include"
        REQUIRES app_types board_bsp cli_service config_manager display_ui dsp_audio_engine esp_timer freertos log sensor_acq
)