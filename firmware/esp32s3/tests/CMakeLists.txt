cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(encoder_parser_test)

target_sources(app PRIVATE
  src/test_encoder.c
  src/test_odom.c
  src/test_sensors.c
  ../src/encoder.c
  ../src/odom.c
  ../src/imu.c
  ../src/lidar.c
)
target_include_directories(app PRIVATE ../src)
