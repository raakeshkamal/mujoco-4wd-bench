#!/usr/bin/env bash
# Runs on every `docker run`. Keeps a fresh --rm container working:
# picks the SDK that matches the Zephyr version in the workspace,
# puts the SDK compilers on PATH, registers the SDK with CMake
# (~/.cmake is not on the /work mount), and checks host gdb.
# Never blocks the shell: warnings instead of exit.
set -u

WORKSPACE="/work/zephyrproject"

# Shared SDK selection and PATH setup (also used by login shells).
. /usr/local/bin/sdk-env.sh

# 1. Register that SDK with CMake if this container has no entry yet.
#    ~/.cmake lives in the container layer, so every --rm run starts
#    with an empty registry.
if [ -n "${ZEPHYR_SDK_INSTALL_DIR:-}" ]; then
    EXPORT_SCRIPT="$ZEPHYR_SDK_INSTALL_DIR/cmake/zephyr_sdk_export.cmake"
    REG_DIR="$HOME/.cmake/packages/Zephyr-sdk"
    if [ -f "$EXPORT_SCRIPT" ]; then
        if ! grep -r -q "$ZEPHYR_SDK_INSTALL_DIR/cmake" "$REG_DIR/" 2>/dev/null; then
            cmake -P "$EXPORT_SCRIPT" >/dev/null 2>&1 \
                || echo "[entrypoint] WARNING: CMake SDK registration failed"
        fi
    fi
fi

# 2. Host gdb must exist. The image ships it; this fallback covers
#    running an image built before gdb was added.
if ! command -v gdb >/dev/null 2>&1; then
    echo "[entrypoint] gdb missing from image - installing via apt..."
    apt-get update -qq && apt-get install -y -qq gdb >/dev/null 2>&1 \
        || echo "[entrypoint] WARNING: gdb install failed - run 'apt-get update && apt-get install -y gdb' by hand"
fi

# 3. A build folder configured before gdb existed caches
#    CMAKE_GDB-NOTFOUND and writes no gdb line into runners.yaml.
#    west debug then dies even though gdb is present now.
RUNNERS_YAML="$WORKSPACE/build/zephyr/runners.yaml"
if [ -f "$RUNNERS_YAML" ] && ! grep -q 'gdb:' "$RUNNERS_YAML"; then
    echo "[entrypoint] WARNING: $RUNNERS_YAML has no gdb entry (stale configure)."
    echo "[entrypoint] Run a pristine build once: west build --pristine -b <board> <app>"
fi

echo "[entrypoint] ZEPHYR_SDK_INSTALL_DIR=${ZEPHYR_SDK_INSTALL_DIR:-<unset>}"
echo "[entrypoint] ZEPHYR_TOOLCHAIN_VARIANT=$ZEPHYR_TOOLCHAIN_VARIANT"
echo "[entrypoint] gdb=$(command -v gdb 2>/dev/null || echo MISSING)"
echo "[entrypoint] arm-zephyr-eabi-gcc=$(command -v arm-zephyr-eabi-gcc 2>/dev/null || echo MISSING)"

if [ $# -eq 0 ]; then
    exec bash
else
    exec "$@"
fi
