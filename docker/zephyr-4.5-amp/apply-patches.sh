#!/usr/bin/env bash
# Apply the ESP32-S3 AMP + PSRAM fixes from patches/ to the Zephyr workspace.
# Idempotent: patches that are already applied are skipped.
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ZEPHYR_AMP="${ZEPHYR_AMP:-$HOME/Documents/zephyr-4.5}"
ZEPHYR_DIR="$ZEPHYR_AMP/zephyrproject/zephyr"

if [[ ! -d "$ZEPHYR_DIR/.git" ]]; then
  printf 'Zephyr workspace not found at %s\n' "$ZEPHYR_DIR" >&2
  exit 1
fi

shopt -s nullglob
patches=("$SCRIPT_DIR"/patches/*.patch)
if [[ ${#patches[@]} -eq 0 ]]; then
  printf 'No patches found in %s/patches\n' "$SCRIPT_DIR" >&2
  exit 1
fi

for patch in "${patches[@]}"; do
  name="$(basename "$patch")"
  if git -C "$ZEPHYR_DIR" apply --reverse --check "$patch" >/dev/null 2>&1; then
    printf 'already applied: %s\n' "$name"
  elif git -C "$ZEPHYR_DIR" apply --check "$patch" >/dev/null 2>&1; then
    git -C "$ZEPHYR_DIR" apply "$patch"
    printf 'applied: %s\n' "$name"
  else
    printf 'Could not apply %s (Zephyr tree changed?)\n' "$name" >&2
    exit 1
  fi
done
