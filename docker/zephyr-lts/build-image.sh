#!/usr/bin/env bash
# Build the Zephyr LTS Docker image from the tracked files in this folder.
#
# The Dockerfile copies entrypoint.sh, sdk-env.sh, and Zephyr's requirements*.txt
# from the build context. We stage a tiny temporary context so Docker never
# receives the multi-GB Zephyr workspace.
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ZEPHYR_LTS="${ZEPHYR_LTS:-$HOME/Documents/zephyr-lts}"
IMAGE="${ZEPHYR_IMAGE:-zephyr-dev-lts:latest}"
REQ_DIR="$ZEPHYR_LTS/zephyrproject/zephyr/scripts"

if [[ ! -f "$REQ_DIR/requirements.txt" ]]; then
  printf 'Zephyr requirements not found in: %s\n' "$REQ_DIR" >&2
  printf 'Set ZEPHYR_LTS to the workspace root that holds zephyrproject/.\n' >&2
  exit 1
fi

CTX="$(mktemp -d /tmp/zephyr-lts-build.XXXXXX)"
trap 'rm -rf "$CTX"' EXIT

cp "$SCRIPT_DIR/Dockerfile" "$SCRIPT_DIR/entrypoint.sh" "$SCRIPT_DIR/sdk-env.sh" "$CTX/"
mkdir -p "$CTX/zephyrproject/zephyr/scripts"
cp "$REQ_DIR"/requirements*.txt "$CTX/zephyrproject/zephyr/scripts/"

docker build -t "$IMAGE" "$@" "$CTX"
