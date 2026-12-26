cmake_minimum_required(VERSION 3.28.0)

# Reuse the local Wi-Fi credentials written for firmware/esp32s3 (ignored by git).
if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/../esp32s3/wifi.conf)
  list(APPEND EXTRA_CONF_FILE ${CMAKE_CURRENT_SOURCE_DIR}/../esp32s3/wifi.conf)
endif()

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})

project(amp_selftest)

target_sources(app PRIVATE src/main.c)
