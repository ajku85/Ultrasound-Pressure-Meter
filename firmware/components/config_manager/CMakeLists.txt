idf_component_register(
        SRCS "config_manager.c"
        INCLUDE_DIRS "include"
        REQUIRES app_types esp_rom freertos log nvs_flash
)