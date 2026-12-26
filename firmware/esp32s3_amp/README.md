# ESP32-S3 AMP firmware (Zephyr 4.5.1): UDP encoder firmware on core 0 + hello world on core 1

Same firmware logic as `firmware/esp32s3/` (sources reused from
`../esp32s3/src`), ported to the Zephyr 4.5.1 AMP setup with octal PSRAM:

- **Core 0 (PROCPU)**: UDP receiver on port 5005 for encoder ticks, IMU, and
  lidar packets, 100 Hz odometry sender, shell (`encoder stats`, `odom stats`,
  `imu stats`, `lidar stats`, `wifi scan/connect`, `net ...`), Wi-Fi station
  using `firmware/esp32s3/wifi.conf` when present, 6 MB PSRAM heap.
- **Core 1 (APPCPU)**: hello-world worker, sends an IPM message every 2 s;
  core 0 prints it as `udp_encoder: APPCPU: hello world from APPCPU #N`.

Needs the Zephyr 4.5.1 patches in `docker/zephyr-4.5-amp/patches/` (applied by
`docker/zephyr-4.5-amp/setup-workspace.sh` / `apply-patches.sh`) and the
32/4.5.1 Docker image `zephyr-dev-4.5-amp:latest`.

## Build and flash

```bash
./docker/zephyr-4.5-amp/west.sh build --pristine --sysbuild \
  -b esp32s3_devkitc/esp32s3/procpu \
  -d /work/scratch/fw-amp-build \
  /bench/firmware/esp32s3_amp \
  -S espressif-flash-16M

./docker/zephyr-4.5-amp/flash-amp.sh "$HOME/Documents/zephyr-4.5/scratch/fw-amp-build"
```

## Run the MuJoCo bench against the board

```bash
uv run python bench.py --headless --demo --real-time --udp 192.168.0.200 --duration 10
```

The board IP is printed on the console as `UDP encoder listener: <ip>:5005`.
Verified output from the board after one 8.1 s demo run (11412 encoder ticks,
606 IMU frames, 923 lidar packets sent):

```
encoder stats: received/handled 10152 ticks, lost 1260 (Wi-Fi UDP), invalid 0
odom stats:    pose x=360 mm y=-73 mm heading=177.3 deg, sent=915 errors=0
imu stats:     packets=564 lost=42 invalid=0, last quat w=846 x=10 y=6 z=-531
lidar stats:   packets=847 samples=29872 laps=44 invalid=0 checksum_failures=0
APPCPU:        hello world from APPCPU #N every 2 s (IPM)
```

## HTTP FOTA (over-the-air updates, no serial needed)

The firmware uses MCUboot dual-bank swap-using-offset (`slot0_partition`
0x20000, `slot1_partition` 0x5f0000) and Zephyr's `fota_http` library. The
update covers image 0 (core 0; the APPCPU hello-world image at 0xbc0000 is not
part of the OTA).

### Automatic updates (default)

Put the URL of the image to poll in `firmware/esp32s3_amp/fota.conf`
(gitignored, machine-specific):

```conf
CONFIG_APP_FOTA_URL="http://<mac-ip>:8000/zephyr.signed.bin"
CONFIG_APP_FOTA_POLL_SECONDS=15
CONFIG_APP_FOTA_AUTO_CONFIRM_SECONDS=20
```

Build with a version (so the board and server can be told apart):

```bash
./docker/zephyr-4.5-amp/west.sh build --pristine --sysbuild \
  -b esp32s3_devkitc/esp32s3/procpu \
  -d /work/scratch/fw-amp-v2-build \
  /bench/firmware/esp32s3_amp \
  -S espressif-flash-16M \
  -- '-DCONFIG_MCUBOOT_IMGTOOL_SIGN_VERSION="2.0.0"'
```

Serve the signed image from the Mac (any HTTP server works):

```bash
cd ~/Documents/zephyr-4.5/scratch/fw-amp-v2-build/esp32s3_amp/zephyr
python3 -m http.server 8000 --bind 0.0.0.0
```

What the firmware does once Wi-Fi/DHCP is up:

1. Once per `CONFIG_APP_FOTA_POLL_SECONDS` it HTTP-GETs the first bytes of the
   URL and parses the MCUboot header, comparing the version with the running
   image (IPv4 literal URLs only).
2. If the server has a newer version it downloads the image into the secondary
   slot with `fota_http_download_async()` (progress logged at 25/50/75/100%),
   then `fota_http_apply(0, false)` (test image) and reboots.
3. MCUboot swaps banks (swap-using-offset) and boots the new image.
4. After Wi-Fi is up the new image confirms itself after
   `CONFIG_APP_FOTA_AUTO_CONFIRM_SECONDS` (20 s); if it never gets that far,
   the next reset reverts to the previous image.

Verified on the board: v1.0.0 booted, saw 2.0.0 on the server, downloaded
784180 bytes in ~8 s and rebooted; MCUboot swapped, v2.0.0 came up and
confirmed itself after 20 s ("FOTA: running image confirmed (0)"). No serial
connection was used during the update.

### Manual updates from the shell

The `fota` shell command and `kernel reboot` are also enabled:

```text
uart:~$ fota download http://192.168.0.67:8000/zephyr.signed.bin
uart:~$ fota apply            # or: fota apply permanent
uart:~$ kernel reboot cold
uart:~$ fota status
uart:~$ fota confirm          # only needed for a test image
```

`fota cancel`, `fota erase` and `fota status` are available too.
`CONFIG_FOTA_HTTP_REJECT_DOWNGRADE=y` refuses images older than the running one.

