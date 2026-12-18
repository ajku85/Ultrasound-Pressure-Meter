idf_component_register(
        SRCS "test_ultrasonic_suite.c"
        INCLUDE_DIRS "."
        REQUIRES app_controller app_types cli_service config_manager display_ui dsp_audio_engine esp_system esp_timer freertos log sensor_acq
)