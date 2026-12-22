#!/usr/bin/env bash
# Build zephyr-dev-4.5-amp:latest from the tracked files in this folder.
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ZEPHYR_AMP="${ZEPHYR_AMP:-$HOME/Documents/zephyr-4.5}"
IMAGE="${ZEPHYR_IMAGE:-zephyr-dev-4.5-amp:latest}"
REQ_DIR="$ZEPHYR_AMP/zephyrproject/zephyr/scripts"

if [[ ! -f "$REQ_DIR/requirements.txt" ]]; then
  printf 'Zephyr requirements not found in: %s\n' "$REQ_DIR" >&2
  printf 'Run %s/setup-workspace.sh first (or set ZEPHYR_AMP to your 4.5.1 workspace).\n' "$SCRIPT_DIR" >&2
  exit 1
fi

CTX="$(mktemp -d /tmp/zephyr-4.5-build.XXXXXX)"
trap 'rm -rf "$CTX"' EXIT

cp "$SCRIPT_DIR/Dockerfile" "$SCRIPT_DIR/entrypoint.sh" "$SCRIPT_DIR/sdk-env.sh" "$CTX/"
mkdir -p "$CTX/zephyrproject/zephyr/scripts"
cp "$REQ_DIR"/requirements*.txt "$CTX/zephyrproject/zephyr/scripts/"

docker build -t "$IMAGE" "$@" "$CTX"
