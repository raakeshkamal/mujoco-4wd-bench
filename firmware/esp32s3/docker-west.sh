#!/usr/bin/env bash
# Run west in the existing Zephyr Docker image with both project mounts.
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
BENCH_DIR="$(cd -- "$SCRIPT_DIR/../.." && pwd)"
ZEPHYR_LTS="${ZEPHYR_LTS:-$HOME/Documents/zephyr-lts}"
IMAGE="${ZEPHYR_IMAGE:-zephyr-dev-lts:latest}"

if [[ ! -d "$ZEPHYR_LTS/zephyrproject" ]]; then
  printf 'Zephyr workspace not found: %s\n' "$ZEPHYR_LTS" >&2
  exit 1
fi

if [[ $# -eq 0 ]]; then
  set -- bash
fi
# Automated calls have no TTY. Interactive terminal calls keep one.
DOCKER_TTY=""
if [[ -t 0 && -t 1 ]]; then
  DOCKER_TTY="-it"
fi

case "$1" in
  build)
    shift
    exec docker run --rm $DOCKER_TTY \
      -v "$BENCH_DIR:/bench" \
      -v "$ZEPHYR_LTS:/work" \
      "$IMAGE" bash -lc 'cd /work/zephyrproject && west build --board esp32s3_devkitc/esp32s3/procpu --build-dir /bench/firmware/esp32s3/build /bench/firmware/esp32s3 "$@"' _ "$@"
    ;;
  flash)
    shift
    exec docker run --rm $DOCKER_TTY \
      -v "$BENCH_DIR:/bench" \
      -v "$ZEPHYR_LTS:/work" \
      "$IMAGE" bash -lc 'cd /work/zephyrproject && west flash --build-dir /bench/firmware/esp32s3/build "$@"' _ "$@"
    ;;
  west)
    shift
    exec docker run --rm $DOCKER_TTY \
      -v "$BENCH_DIR:/bench" \
      -v "$ZEPHYR_LTS:/work" \
      "$IMAGE" bash -lc 'cd /work/zephyrproject && west "$@"' _ "$@"
    ;;
  *)
    exec docker run --rm $DOCKER_TTY \
      -v "$BENCH_DIR:/bench" \
      -v "$ZEPHYR_LTS:/work" \
      "$IMAGE" "$@"
    ;;
esac
