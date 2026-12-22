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
