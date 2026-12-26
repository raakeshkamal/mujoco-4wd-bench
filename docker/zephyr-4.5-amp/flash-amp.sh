#!/usr/bin/env bash
# Flash a Zephyr 4.5.1 sysbuild AMP build (mcuboot + PROCPU + APPCPU) from macOS.
# Docker Desktop cannot attach /dev/cu.* USB serial ports, so this runs esptool
# on the host through uv.
set -euo pipefail

BUILD_DIR="${1:?usage: flash-amp.sh <sysbuild-build-dir> [serial-port]}"
PORT="${2:-${ESP_SERIAL_PORT:-/dev/cu.usbmodem5AF71036361}}"

if [[ ! -f "$BUILD_DIR/domains.yaml" ]]; then
  printf 'Not a sysbuild build directory (missing domains.yaml): %s\n' "$BUILD_DIR" >&2
  exit 1
fi

MAIN_APP="$(awk '/^default:/ {print $2; exit}' "$BUILD_DIR/domains.yaml")"
REMOTE_APP="$(awk '/^  - name:/ {print $3}' "$BUILD_DIR/domains.yaml" | grep -E '_remote$' | head -n1)"

if [[ -z "$MAIN_APP" || -z "$REMOTE_APP" ]]; then
  printf 'Could not find main/remote app names in %s/domains.yaml\n' "$BUILD_DIR" >&2
  exit 1
fi

MCUBOOT="$BUILD_DIR/mcuboot/zephyr/zephyr.bin"
PROCPU="$BUILD_DIR/$MAIN_APP/zephyr/zephyr.signed.bin"
APPCPU="$BUILD_DIR/$REMOTE_APP/zephyr/zephyr.signed.bin"

for f in "$MCUBOOT" "$PROCPU" "$APPCPU"; do
  if [[ ! -f "$f" ]]; then
    printf 'Missing image: %s\n' "$f" >&2
    exit 1
  fi
done

printf 'Flashing via %s:\n  mcuboot  0x0       %s\n  procpu   0x20000   %s\n  appcpu   0xbc0000  %s\n' \
  "$PORT" "$MCUBOOT" "$PROCPU" "$APPCPU"

uvx --quiet 'esptool>=5' --port "$PORT" --baud "${ESP_BAUD_RATE:-460800}" write_flash \
  --flash_mode dio --flash_freq 80m --flash_size 16MB \
  0x0 "$MCUBOOT" 0x20000 "$PROCPU" 0xbc0000 "$APPCPU"
