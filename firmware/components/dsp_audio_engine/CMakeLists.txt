idf_component_register(
        SRCS "dsp_audio_engine.c"
        INCLUDE_DIRS "include"
        REQUIRES app_types esp_timer freertos log
)