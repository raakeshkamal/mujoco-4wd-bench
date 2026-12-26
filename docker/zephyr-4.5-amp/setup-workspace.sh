#!/usr/bin/env bash
# Set up a separate Zephyr 4.5.1 workspace and SDK 1.0.1 for zephyr-dev-4.5-amp.
#
# Layout created on the host (mounted at /work in containers):
#   $ZEPHYR_AMP/zephyrproject   Zephyr v4.5.1 west workspace + hal blobs
#   $ZEPHYR_AMP/sdk/zephyr-sdk-1.0.1  Linux aarch64 SDK with Xtensa ESP32-S3 toolchain
#
# Never touches ~/Documents/zephyr-lts or zephyr-dev-lts:latest.
set -euo pipefail

ZEPHYR_AMP="${ZEPHYR_AMP:-$HOME/Documents/zephyr-4.5}"
ZEPHYR_TAG="${ZEPHYR_TAG:-v4.5.1}"
# Used only to run west and Linux SDK setup.sh before the new image exists.
BOOTSTRAP_IMAGE="${ZEPHYR_BOOTSTRAP_IMAGE:-zephyr-dev-4.5-amp:latest}"

mkdir -p "$ZEPHYR_AMP/sdk"
ZEPHYR_AMP="$(cd "$ZEPHYR_AMP" && pwd)"
WS="$ZEPHYR_AMP/zephyrproject"

if ! docker image inspect "$BOOTSTRAP_IMAGE" >/dev/null 2>&1; then
  printf 'Bootstrap image %s is missing. Build docker/zephyr-4.5-amp first.\n' "$BOOTSTRAP_IMAGE" >&2
  exit 1
fi

lts_exec() {
  docker run --rm -v "$ZEPHYR_AMP:/work" "$BOOTSTRAP_IMAGE" bash -lc "$1"
}

echo "=== 1. Zephyr workspace ($ZEPHYR_TAG) in $WS ==="
if [[ ! -f "$WS/.west/config" ]]; then
  lts_exec "west init -m https://github.com/zephyrproject-rtos/zephyr --mr '$ZEPHYR_TAG' /work/zephyrproject"
else
  echo "Workspace already initialized, reusing."
fi

echo "=== 2. west update (this downloads Zephyr modules on first run) ==="
lts_exec "cd /work/zephyrproject && west update"

echo "=== 3. Fetch Wi-Fi/Bluetooth binary blobs for hal_espressif ==="
# -a auto-accepts blob licenses for non-interactive runs.
lts_exec "uv pip install -q jsonschema && cd /work/zephyrproject && west blobs fetch -a hal_espressif"

SDK_VER="$(tr -d '[:space:]' < "$WS/zephyr/SDK_VERSION")"
SDK_REL_DIR="$ZEPHYR_AMP/sdk/zephyr-sdk-$SDK_VER"
echo "=== 4. Zephyr SDK $SDK_VER (workspace wants SDK_VERSION=$SDK_VER) ==="

if [[ ! -d "$SDK_REL_DIR/gnu/xtensa-espressif_esp32s3_zephyr-elf" ]]; then
  TARBALL_NAME="zephyr-sdk-${SDK_VER}_linux-aarch64_minimal.tar.xz"
  TARBALL="$ZEPHYR_AMP/sdk/$TARBALL_NAME"
  SUMS="$ZEPHYR_AMP/sdk/sha256.sum"

  echo "Downloading sha256.sum via gh..."
  gh release download "v$SDK_VER" -R zephyrproject-rtos/sdk-ng \
    --pattern "sha256.sum" --dir "$ZEPHYR_AMP/sdk" --clobber

  if [[ -f "$TARBALL" ]]; then
    echo "Found existing tarball, checking checksum..."
    lts_exec "cd /work/sdk && sha256sum -c --ignore-missing sha256.sum" || {
      echo "Checksum mismatch on cached tarball, re-downloading."
      gh release download "v$SDK_VER" -R zephyrproject-rtos/sdk-ng \
        --pattern "$TARBALL_NAME" --dir "$ZEPHYR_AMP/sdk" --clobber
    }
  else
    echo "Downloading minimal SDK archive (~65 MB) via gh..."
    gh release download "v$SDK_VER" -R zephyrproject-rtos/sdk-ng \
      --pattern "$TARBALL_NAME" --dir "$ZEPHYR_AMP/sdk" --clobber
  fi

  echo "Verifying SHA-256 checksum..."
  lts_exec "cd /work/sdk && sha256sum -c --ignore-missing sha256.sum"

  echo "Extracting minimal SDK..."
  tar -xf "$TARBALL" -C "$ZEPHYR_AMP/sdk"
fi

if [[ ! -d "$SDK_REL_DIR/gnu/xtensa-espressif_esp32s3_zephyr-elf" ]] || \
   [[ ! -d "$SDK_REL_DIR/hosttools" ]]; then
  echo "Installing xtensa-espressif_esp32s3_zephyr-elf toolchain and Linux host tools inside container..."
  lts_exec "cd /work/sdk/zephyr-sdk-$SDK_VER && ./setup.sh -t xtensa-espressif_esp32s3_zephyr-elf -h"
fi

echo "=== 5. Apply ESP32-S3 AMP + PSRAM fixes to the Zephyr tree ==="
"$SCRIPT_DIR/apply-patches.sh"

echo "=== Workspace and SDK ready ==="
echo "Next steps:"
echo "  ./docker/zephyr-4.5-amp/build-image.sh"
