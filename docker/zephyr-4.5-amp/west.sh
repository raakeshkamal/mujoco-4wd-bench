#!/usr/bin/env bash
# Run west (or a shell) inside the 4.5 AMP image with workspace and bench mounted.
# Mount layout:
#   $ZEPHYR_AMP  -> /work   (holds zephyrproject/ and sdk/)
#   bench repo   -> /bench
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
BENCH_DIR="$(cd -- "$SCRIPT_DIR/../.." && pwd)"
ZEPHYR_AMP="${ZEPHYR_AMP:-$HOME/Documents/zephyr-4.5}"
IMAGE="${ZEPHYR_IMAGE:-zephyr-dev-4.5-amp:latest}"

if [[ ! -d "$ZEPHYR_AMP/zephyrproject/.west" ]]; then
  printf 'Zephyr 4.5 workspace not found at %s/zephyrproject\n' "$ZEPHYR_AMP" >&2
  printf 'Run %s/setup-workspace.sh first.\n' "$SCRIPT_DIR" >&2
  exit 1
fi

DOCKER_TTY=""
if [[ -t 0 && -t 1 ]]; then
  DOCKER_TTY="-it"
fi

if [[ $# -eq 0 ]]; then
  exec docker run --rm $DOCKER_TTY \
    -v "$ZEPHYR_AMP:/work" \
    -v "$BENCH_DIR:/bench" \
    -w /work/zephyrproject \
    "$IMAGE" bash
fi

if [[ "$1" == "bash" || "$1" == "sh" ]]; then
  exec docker run --rm $DOCKER_TTY \
    -v "$ZEPHYR_AMP:/work" \
    -v "$BENCH_DIR:/bench" \
    -w /work/zephyrproject \
    "$IMAGE" "$@"
fi

exec docker run --rm $DOCKER_TTY \
  -v "$ZEPHYR_AMP:/work" \
  -v "$BENCH_DIR:/bench" \
  -w /work/zephyrproject \
  "$IMAGE" west "$@"
