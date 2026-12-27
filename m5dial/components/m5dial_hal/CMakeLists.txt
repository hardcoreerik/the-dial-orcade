idf_component_register(
    SRCS "m5dial_hal.c" "knob_controls.c"
    INCLUDE_DIRS "." "include"
    REQUIRES driver esp_lcd esp_timer
)
target_compile_options(${COMPONENT_LIB} PRIVATE -O2)
