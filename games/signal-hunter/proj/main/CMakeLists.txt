idf_component_register(SRCS "main.c" "knob_controls.c" INCLUDE_DIRS "."
    REQUIRES esp_rtl_sdr app_update esp_lcd esp_driver_spi esp_driver_gpio
             esp_driver_i2c esp_driver_i2s esp_driver_ledc nvs_flash
             esp_timer heap freertos log)
target_compile_options(${COMPONENT_LIB} PRIVATE -O2)
