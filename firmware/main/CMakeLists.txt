idf_component_register(
        SRCS "main.c"
        INCLUDE_DIRS "."
        REQUIRES app_controller app_types log testbench
)