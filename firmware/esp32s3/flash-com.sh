#!/usr/bin/env bash
# Flash through the macOS COM/UART adapter using the Zephyr Docker image.
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ZEPHYR_LTS="${ZEPHYR_LTS:-$HOME/Documents/zephyr-lts}"
SERIAL_PORT="${ESP_SERIAL_PORT:-/dev/cu.usbmodem5AF71036361}"
RFC_PORT="${ESP_RFC2217_PORT:-4001}"
ESPTOOL_SERVER="$ZEPHYR_LTS/zephyrproject/modules/hal/espressif/tools/esptool_py/esp_rfc2217_server.py"

if [[ ! -e "$SERIAL_PORT" ]]; then
  printf 'Serial port not found: %s\n' "$SERIAL_PORT" >&2
  exit 1
fi
if [[ ! -f "$ESPTOOL_SERVER" ]]; then
  printf 'esptool RFC 2217 server not found: %s\n' "$ESPTOOL_SERVER" >&2
  exit 1
fi

LOG="${TMPDIR:-/tmp}/esp32s3-rfc2217.log"
uv run --with 'esptool==4.7.0' --with 'pyserial==3.5' \
  python "$ESPTOOL_SERVER" -p "$RFC_PORT" "$SERIAL_PORT" >"$LOG" 2>&1 &
server_pid=$!
cleanup() {
  kill "$server_pid" 2>/dev/null || true
  wait "$server_pid" 2>/dev/null || true
}
trap cleanup EXIT

# Give the host-side serial server time to open the adapter.
sleep 5
if ! kill -0 "$server_pid" 2>/dev/null; then
  printf 'RFC 2217 server failed to start. See %s\n' "$LOG" >&2
  tail -30 "$LOG" >&2
  exit 1
fi

"$SCRIPT_DIR/docker-west.sh" flash \
  --esp-device "rfc2217://host.docker.internal:${RFC_PORT}?ign_set_control" \
  --esp-baud-rate "${ESP_BAUD_RATE:-115200}" \
  --esp-flash-size 16MB \
  --esp-flash-freq 80m \
  --esp-flash-mode dio "$@"
