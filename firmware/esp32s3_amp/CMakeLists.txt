cmake_minimum_required(VERSION 3.28.0)

# Reuse the local Wi-Fi credentials (ignored by git) written for firmware/esp32s3.
if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/../esp32s3/wifi.conf)
  list(APPEND EXTRA_CONF_FILE ${CMAKE_CURRENT_SOURCE_DIR}/../esp32s3/wifi.conf)
endif()

# Optional local HTTP FOTA URL config (ignored by git).
if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/fota.conf)
  list(APPEND EXTRA_CONF_FILE ${CMAKE_CURRENT_SOURCE_DIR}/fota.conf)
endif()

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})

project(esp32s3_amp)

target_sources(app PRIVATE
  src/main.c
  ../esp32s3/src/encoder.c
  ../esp32s3/src/odom.c
  ../esp32s3/src/imu.c
  ../esp32s3/src/lidar.c
)

target_include_directories(app PRIVATE src ../esp32s3/src)
