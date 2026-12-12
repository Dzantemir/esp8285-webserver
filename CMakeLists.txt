cmake_minimum_required(VERSION 3.5)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
set(EXCLUDE_COMPONENTS app_update coap esp_http_client esp_https_ota freemodbus mdns mqtt)
project(esp8285_smart_ap)



















# ESP8266 Tools: partition bin links -- BEGIN
# Bug #8.1 fix: only flash data_spiffs.bin when SPIFFS storage is actually
# used (SPIFFS-only or dual SPIFFS+SD mode) AND the file exists. Previously,
# the image was flashed whenever a custom partition table was selected —
# even in SD-only mode (pointless, the SPIFFS partition would be empty) or
# when the file was missing (esptool build error). Now we check both the
# storage mode config symbols and file existence before registering the
# flash target.
if(CONFIG_PARTITION_TABLE_CUSTOM)
    if((CONFIG_SMART_AP_STORAGE_SPIFFS OR CONFIG_SMART_AP_STORAGE_SPIFFS_SD)
       AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/data_spiffs.bin")
        esptool_py_flash_project_args(storage 0xB0000 "${CMAKE_CURRENT_SOURCE_DIR}/data_spiffs.bin" FLASH_IN_PROJECT)
    endif()
endif()
# ESP8266 Tools: partition bin links -- END
