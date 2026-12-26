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
