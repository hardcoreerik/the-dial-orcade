cmake_minimum_required(VERSION 3.16)
set(EXCLUDE_COMPONENTS bt esp_wifi wpa_supplicant lwip esp_netif esp_http_client
    esp_http_server esp_https_ota esp-tls tcp_transport mqtt protocomm openthread
    ieee802154 esp_coex fatfs sdmmc spiffs wear_levelling console esp_gdbstub
    unity cmock esp_hid esp_local_ctrl esp_eth esp_websocket_client)
# Shared M5Dial HAL + knob_controls live at dial-orcade-m5dial/components
set(EXTRA_COMPONENT_DIRS ${CMAKE_CURRENT_LIST_DIR}/../../../components)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(m5dial_signal_hunter)
