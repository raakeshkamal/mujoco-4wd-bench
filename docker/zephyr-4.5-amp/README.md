# Zephyr 4.5.1 image: octal PSRAM + Wi-Fi + dual-core AMP

This is a second, separate Docker setup. It does not touch the LTS setup
(`docker/zephyr-lts/`, `zephyr-dev-lts:latest`, or `~/Documents/zephyr-lts`).

- **Zephyr version:** `v4.5.1` (`v4.5.1` has both Wi-Fi + PSRAM fixes: separate
  internal vs PSRAM allocation from 4.2, plus PR #109603 fixing the PSRAM heap
  window overlap that broke Wi-Fi on 4.4).
- **Image tag:** `zephyr-dev-4.5-amp:latest`
- **Host workspace folder:** `~/Documents/zephyr-4.5` (override with `ZEPHYR_AMP`)
  - `zephyrproject/` — Zephyr `v4.5.1` west workspace with Wi-Fi blobs fetched.
  - `sdk/zephyr-sdk-1.0.1/` — Zephyr SDK `1.0.1` (Linux aarch64) with only the
    `xtensa-espressif_esp32s3_zephyr-elf` toolchain and Linux host tools installed.
- **Why this image differs from LTS:** adds `esptool>=5.3.0` (needed by Zephyr
  4.5 `hal_espressif`, whose CMake calls `esptool` directly). The rest is the same
  Debian 12 + Python 3.12 + CMake `<4` recipe.

## One-time setup (already run on this machine)

From the repository root:

```bash
./docker/zephyr-4.5-amp/setup-workspace.sh
./docker/zephyr-4.5-amp/build-image.sh
```

`setup-workspace.sh` is idempotent and safe to re-run. It runs `setup.sh` inside a
Linux container so the SDK toolchain and host tools are Linux binaries, not macOS
binaries.

To rebuild `zephyr-dev-4.5-amp:latest` after editing files in this folder:

```bash
./docker/zephyr-4.5-amp/build-image.sh
```

## Running west

Use `west.sh` to run `west` inside the image with `/work` (Zephyr workspace + SDK)
and `/bench` (this repo) mounted:

```bash
# Run a west command
./docker/zephyr-4.5-amp/west.sh build ...

# Open a shell in the container
./docker/zephyr-4.5-amp/west.sh
```

## Verified smoke tests

### 1. Octal PSRAM + Wi-Fi

Settings are saved in `config/psram-wifi.conf`. For devicetree on `v4.5.1`, `psram0`
must be enabled with 8 MB size (set `status = "okay"` and `size = <DT_SIZE_M(8)>`).
Do not load an older `.conf` that sets `CONFIG_ESP_SPIRAM=n` after this one.

Official snippet equivalent on `v4.5.1`:
`-S espressif-flash-16M -S espressif-psram-8M -S espressif-psram-wifi` plus
`CONFIG_SPIRAM_MODE_OCT=y` and `CONFIG_SPIRAM_SPEED_80M=y`.

Key facts on `v4.5.1`:
- `k_malloc()` allocates from internal RAM. Internal Wi-Fi wrappers use `k_malloc()`,
  so Wi-Fi DMA buffers always stay in internal SRAM.
- With `ESP_WIFI_HEAP_SPIRAM=y`, non-DMA Wi-Fi buffers come from the PSRAM heap.
- `SPIRAM_MODE` defaults to QUAD, so `SPIRAM_MODE_OCT=y` must be set explicitly.
- `SPIRAM_SPEED_80M` requires `CONFIG_ESPTOOLPY_FLASHFREQ_80M=y`.
- Leave `espressif-psram-reloc` off unless you specifically need code/rodata in PSRAM.

### 2. Dual-core AMP (`--sysbuild` + `procpu` + `appcpu`)

On Zephyr 4.5.1, ESP32-S3 AMP works like this:

- Uses sysbuild (`--sysbuild`) with MCUboot. `appcpu` images require the MCUboot
  image format (`default_appcpu.ld` enforces this).
- Core 0 (`esp32s3_devkitc/esp32s3/procpu`) and core 1 (`.../appcpu`) run two separate
  Zephyr images linked by `ipm0` (`CONFIG_IPM=y`, `&ipm0 { status = "okay"; };`).
- A `sysbuild.cmake` file in the app registers the remote image with
  `ExternalZephyrProject_Add(...)` (see `samples/drivers/ipm/ipm_esp32/sysbuild.cmake`).
  Note: the main image target name in sysbuild follows the main app directory name;
  keep `add_dependencies(...)` in `sysbuild.cmake` consistent with it.
- 16 MB flash AMP partitions are in `config/amp-flash-16m.overlay`. Apply that same
  partition layout to both the procpu and remote appcpu builds so
  `slot0_appcpu_partition` is `0xbc0000` in both.
- `printk()` / console UART are silent on APPCPU in Zephyr. Use `ets_printf()` on
  core 1 for debug text, or send data over IPM and `printk()` on core 0.

Tested build command (builds all three images: `mcuboot`, `ipm_esp32`, `ipm_esp32_remote`):

```bash
./docker/zephyr-4.5-amp/west.sh build --pristine --sysbuild \
  -b esp32s3_devkitc/esp32s3/procpu \
  -d /tmp/amp-psram-smoke \
  /work/zephyrproject/zephyr/samples/drivers/ipm/ipm_esp32 \
  -S espressif-flash-16M
```

## Hardware-verified: AMP + octal PSRAM + Wi-Fi on ESP32-S3 N16R8

Tested on a real ESP32-S3 DevKitC N16R8 (16 MB flash, 8 MB octal PSRAM, Zephyr 4.5.1 + SDK 1.0.1). The self-test firmware lives in `firmware/esp32s3_amp_selftest/`:

- Core 0 (PROCPU): `esp_psram_get_size()` + 4 MB write/read pattern test from the PSRAM heap, Wi-Fi scan, connect to the SSID/PSK from `firmware/esp32s3/wifi.conf` (the app pulls that gitignored file in automatically when it exists), DHCP, then IPM ping-pong to core 1.
- Core 1 (APPCPU): IPM responder.

Build and flash:

```bash
./docker/zephyr-4.5-amp/west.sh build --pristine --sysbuild \
  -b esp32s3_devkitc/esp32s3/procpu \
  -d /work/scratch/amp-selftest-build \
  /bench/firmware/esp32s3_amp_selftest \
  -S espressif-flash-16M

./docker/zephyr-4.5-amp/flash-amp.sh "$HOME/Documents/zephyr-4.5/scratch/amp-selftest-build"
```

`flash-amp.sh` runs esptool on the host (Docker cannot attach `/dev/cu.*`) and flashes mcuboot, PROCPU and APPCPU together. Expected console output:

```
=== AMP + OCTAL PSRAM + WIFI TEST (Zephyr 4.5.1) ===
PSRAM: esp_psram_get_size() = 8388608 bytes
PSRAM: alloc 4194304 bytes at 0x3c086198 OK
PSRAM: pattern check over 4194304 bytes -> 0 errors [PASS]
IPM: ipm0 ready
WIFI: scan done: 19 APs seen, target SSID seen=1
WIFI: DHCP bound
WIFI: DHCP: IPv4 = 192.168.0.200
WIFI: connected + DHCP OK
IPM: PRO -> APP 'ping 1'
IPM: APP -> PRO 'pong 1 from APP_CPU ticks ...'
```

### Required Zephyr 4.5.1 patches

Two bugs break AMP when PSRAM is in use. `setup-workspace.sh` (and `apply-patches.sh` on its own) applies `patches/` to the workspace copy of Zephyr; they are not in v4.5.1 upstream:

1. `0001-esp32s3-write-back-dcache-before-appcpu-rom-map.patch` — from upstream PR #121965. `esp_appcpu_image_load()` calls `map_rom_segments(1, &rom)`, which disables the cache without writing back dirty DCache lines, so dirty PSRAM data (the `sys_heap` header) is lost. Fix: `Cache_WriteBack_All()` with interrupts locked around the remap. Without it the PSRAM heap is corrupted as soon as the APPCPU is started.
2. `0002-esp32s3-appcpu-skip-rom-remap.patch` — the APPCPU image's own boot calls `map_rom_segments(0, &map)`, which calls `mmu_hal_unmap_all()`. ESP32-S3 has one shared MMU table, so this wipes the PROCPU's flash and PSRAM mappings. The PROCPU already mapped the APPCPU's ROM segments (`map_rom_segments(1, &rom)`) before starting it, so skip the remap in the APPCPU build.

### Other 4.5.1 details found on hardware

- DHCP uses the net stack (`CONFIG_NET_DHCPV4=y`); there is no `CONFIG_ESP32_WIFI_STA_AUTO_DHCPV4` in 4.x.
- One `net_mgmt_event_callback` per layer: net_mgmt 4.5.1 matches the event layer code, so register one callback for `NET_EVENT_WIFI_*` and a separate one for `NET_EVENT_IPV4_DHCP_BOUND`. A combined mask silently receives nothing.
- `CONFIG_SYSTEM_WORKQUEUE_STACK_SIZE=6144`: the Wi-Fi connect/DHCP event path runs partly on the system workqueue and overflows the default stack otherwise.
- `CONFIG_ESP_SPIRAM_HEAP_SIZE` (6 MB in the self-test) sizes the PSRAM heap window; allocate from it with `shared_multi_heap_alloc(SMH_REG_ATTR_EXTERNAL, ...)`.

## Note on porting the existing firmware from 3.7.2 to 4.5.1

The current C firmware targets Zephyr 3.7.2. When we checked it against `v4.5.1`,
it stopped at Kconfig because `CONFIG_ESP32_WIFI_STA_AUTO_DHCPV4` no longer exists
in 4.x (`CONFIG_WARN_TO_ERROR` turns unknown symbol warnings into errors). DHCP on
4.x starts via networking (`CONFIG_NET_DHCPV4=y` / `net_dhcpv4_start()`). Porting the
firmware `.conf` and C API calls to 4.5.1 is a separate step.

## Flashing on macOS

Docker Desktop cannot attach macOS `/dev/cu.*` USB serial ports directly. On
`v4.5.1` with sysbuild + MCUboot, all images must be flashed (MCUboot at `0x0`,
procpu `image-0` at `0x20000`, appcpu `image-0-appcpu` at `0xbc0000`, or use
sysbuild's merged hex/bin when available). Because AMP uses different flash
offsets and MCUboot from the 3.7.2 simple-boot layout, flash a full sysbuild set
together rather than mixing LTS and 4.5 partitions.
