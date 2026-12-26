# Register the core-1 (APPCPU) hello-world image, same pattern as
# zephyr/samples/drivers/ipm/ipm_esp32/sysbuild.cmake
string(REPLACE "procpu" "appcpu" REMOTE_CPU "${BOARD_QUALIFIERS}")
string(CONFIGURE "${BOARD}/${REMOTE_CPU}" AMP_REMOTE_BOARD)

if(${REMOTE_CPU} STREQUAL ${BOARD_QUALIFIERS})
  message(FATAL_ERROR "BOARD_QUALIFIERS name error. Please check the target board name string.")
endif()

ExternalZephyrProject_Add(
  APPLICATION esp32s3_amp_remote
  SOURCE_DIR ${APP_DIR}/remote
  BOARD ${AMP_REMOTE_BOARD}
)

add_dependencies(esp32s3_amp esp32s3_amp_remote)
sysbuild_add_dependencies(CONFIGURE esp32s3_amp esp32s3_amp_remote)

if(SB_CONFIG_BOOTLOADER_MCUBOOT)
  sysbuild_add_dependencies(FLASH esp32s3_amp_remote mcuboot)
endif()
