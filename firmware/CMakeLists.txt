cmake_minimum_required(VERSION 3.16)

# S2 uses the ROM USB-OTG CDC driver; keep its pinned compatibility fix
# scoped to this target so other chips retain their SDK components.
if(IDF_TARGET STREQUAL "esp32s2")
    list(APPEND EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/platform/esp32s2/esp_usb_cdc_rom_console")
endif()

option(ESP_SDR_STREAMING "Build the S31 Ethernet/high-speed USB receiver" OFF)
if(ESP_SDR_STREAMING)
    if(NOT IDF_TARGET STREQUAL "esp32s31")
        message(FATAL_ERROR "ESP_SDR_STREAMING requires ESP32-S31")
    endif()
    list(APPEND EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/main/targets/esp32s31/streaming")
else()
    set(ENV{IDF_COMPONENT_MANAGER} "0")
endif()
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
# NOTE: upstream sets MINIMAL_BUILD, but IDF v5.4.5 has no such property — without a
# COMPONENTS filter the build pulls in EVERY IDF component dir, including ones whose
# git submodules we deliberately did not download (unity, cmock, spiffs, cJSON,
# protobuf-c, openthread, mqtt...). Exclude them explicitly. None are needed by
# esp-sdr on esp32 (verified: nothing in the dependency closure references them).
set(EXCLUDE_COMPONENTS
    unity cmock spiffs cJSON protobuf-c openthread mqtt
    fatfs wear_levelling esp_https_ota esp_https_server esp_http_server
    protocomm tcp_transport wifi_provisioning esp_hid esp_lcd
    ieee802154 ulp usb esp_psram nvs_sec_provider esp_adc
    app_trace espcoredump esp_gdbstub esp_driver_cam esp_driver_dac
    esp_driver_i2s esp_driver_isp esp_driver_jpeg esp_driver_ledc
    esp_driver_mcpwm esp_driver_parlio esp_driver_pcnt esp_driver_rmt
    esp_driver_sdm esp_driver_touch_sens esp_driver_tsens
    esp_eth esp_higgs efuse esp-security)
idf_build_set_property(MINIMAL_BUILD ON)
idf_build_set_property(ESP_SDR_STREAMING "${ESP_SDR_STREAMING}")
project(esp_sdr)
