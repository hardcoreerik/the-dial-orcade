cmake_minimum_required(VERSION 3.16)
set(EXCLUDE_COMPONENTS bt esp_wifi wpa_supplicant lwip esp_netif esp_http_client
    esp_http_server esp_https_ota esp-tls tcp_transport mqtt protocomm openthread
    ieee802154 esp_coex fatfs sdmmc spiffs wear_levelling console esp_gdbstub
    unity cmock esp_hid esp_local_ctrl esp_eth esp_websocket_client)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(Grand Theft Dial_knob)
