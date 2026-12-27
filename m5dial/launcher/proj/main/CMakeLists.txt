idf_component_register(SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES m5dial_hal nvs_flash app_update esp_partition esp_timer
             esp_common esp_system log heap freertos esp_wifi esp_netif esp_event)
target_compile_options(${COMPONENT_LIB} PRIVATE -O2)

