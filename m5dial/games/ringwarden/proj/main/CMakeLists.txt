idf_component_register(SRCS "main.c" INCLUDE_DIRS "."
    REQUIRES m5dial_hal app_update nvs_flash esp_timer heap freertos log)
target_compile_options(${COMPONENT_LIB} PRIVATE -O3 -fno-math-errno)
