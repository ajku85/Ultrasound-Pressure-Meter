idf_component_register(
        SRCS "cli_service.c"
        INCLUDE_DIRS "include"
        REQUIRES app_types config_manager dsp_audio_engine sensor_acq freertos log
)