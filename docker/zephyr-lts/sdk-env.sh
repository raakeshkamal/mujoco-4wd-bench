#!/usr/bin/env bash
# Sets the Zephyr SDK environment for whatever Zephyr version lives in
# the workspace, then puts every SDK compiler folder on PATH.
# Sourced by the container entrypoint and by /etc/profile.d/sdk-env.sh.
# Safe to source more than once: PATH entries are never duplicated.

WORKSPACE="${WORKSPACE:-/work/zephyrproject}"
SDK_ROOT="${SDK_ROOT:-/work/sdk}"

# 1. Pick the SDK that matches this Zephyr checkout, not whatever a
#    stale -e flag in the run command says. The SDK_VERSION file in the
#    Zephyr tree holds the exact version string (3.7.0 wants 0.16.8,
#    4.5.0 wants 1.0.1).
if [ -f "$WORKSPACE/zephyr/SDK_VERSION" ]; then
    SDK_VER="$(tr -d '[:space:]' < "$WORKSPACE/zephyr/SDK_VERSION")"
    CANDIDATE="$SDK_ROOT/zephyr-sdk-${SDK_VER}"
    if [ -d "$CANDIDATE" ]; then
        export ZEPHYR_SDK_INSTALL_DIR="$CANDIDATE"
    else
        echo "[sdk-env] WARNING: no SDK folder at $CANDIDATE (Zephyr wants $SDK_VER)" >&2
    fi
fi

export ZEPHYR_TOOLCHAIN_VARIANT="${ZEPHYR_TOOLCHAIN_VARIANT:-zephyr}"

# 2. Put every SDK compiler folder on PATH: gcc, nm, objdump, readelf,
#    addr2line and the rest of the cross tools. Two layouts exist.
#    SDK 0.16.x keeps toolchains at <sdk>/<toolchain>/bin.
#    SDK 1.0.x keeps them at <sdk>/gnu/<toolchain>/bin.
if [ -n "${ZEPHYR_SDK_INSTALL_DIR:-}" ] && [ -d "$ZEPHYR_SDK_INSTALL_DIR" ]; then
    SDK_BIN_DIRS=""
    for TOOLCHAIN_DIR in "$ZEPHYR_SDK_INSTALL_DIR"/*-zephyr-elf \
                         "$ZEPHYR_SDK_INSTALL_DIR"/*-zephyr-eabi \
                         "$ZEPHYR_SDK_INSTALL_DIR"/xtensa-*_zephyr-elf \
                         "$ZEPHYR_SDK_INSTALL_DIR"/gnu/*; do
        [ -d "$TOOLCHAIN_DIR/bin" ] || continue
        case ":$PATH:" in
            *":$TOOLCHAIN_DIR/bin:"*) ;;
            *) SDK_BIN_DIRS="$TOOLCHAIN_DIR/bin:$SDK_BIN_DIRS" ;;
        esac
    done
    export PATH="${SDK_BIN_DIRS}${PATH}"
fi
