# ESP32-S3 UDP encoder receiver

Zephyr firmware for the ESP32-S3 DevKitC N16R8. It listens on UDP port 5005
and decodes three streams on the same socket. All of them start with a
big-endian 32-bit sequence number followed by the pack type:

```text
bytes 0-3: stream sequence, uint32 big-endian
byte 4:    pack type (0x01 tick, 0x02 reset, 0x03 odometry back,
                     0x04 IMU, 0x05 lidar)
```

Each stream has its own sequence counter. The encoder tick stream keeps its
exactly seven-byte layout:

| Bytes | Meaning |
| --- | --- |
| 0–3 | Global sequence, unsigned 32-bit big-endian |
| 4 | Pack type: `0x01` encoder tick, `0x02` reset |
| 5 | Wheel ID: 0=FL, 1=FR, 2=RL, 3=RR |
| 6 | Signed direction: `0x01` forward, `0xff` reverse |

A valid tick updates the wheel direction and net tick count, then gives that
wheel's semaphore once. Four consumer threads take the semaphores and count
handled events. The same `encoder_handle_event()` function is intended for a
future GPIO ISR.

The sender emits `0x02` at the start of each run. Reset clears all wheel,
semaphore, invalid-packet, and sequence statistics, then expects tick sequence
`1`. Missing sequence positions increment `lost`. Duplicates and old packets
are rejected without releasing another semaphore.

Malformed datagrams are rejected and counted. The 32-bit sequence wraps after
4,294,967,296 packets. UDP can still reorder or lose packets; the counters make
those events visible but do not retransmit them.

## Simulated sensors (types 0x04 and 0x05)

### IMU frames — pack type 0x04

Byte 5 is the function code, then that frame's payload:

| Function | Payload | Fields |
| --- | --- | --- |
| `0x04` | 18 bytes, 9 × int16 LE | accel xyz, gyro xyz, mag xyz. `accel_g = raw * 16 / 32767`, `gyro_dps = raw * 2000 / 32767` |
| `0x16` | 16 bytes, 4 × float32 LE | quaternion w, x, y, z |
| `0x26` | 12 bytes, 3 × float32 LE | roll, pitch, yaw in radians |

The decoder validates the type, function, and payload length, keeps the latest
raw and scaled values, and applies the same sequence rules as the encoder stream
(lost, duplicate, out-of-order, invalid). Malformed frames increment
`invalid_packets`.

### Lidar packets — pack type 0x05

Bytes 5.. are one T-mini Plus point packet:

```text
AA 55  CT  LSN  FSA(2 LE)  LSA(2 LE)  CS(2 LE)  Si(3) * LSN
Si = intensity, dlow, dhigh
distance_mm = (dhigh << 6) | (dlow >> 2)    (0 = no return)
flag = dlow & 3
angle_deg = (raw_angle >> 1) / 64
```

The decoder checks the header, `LSN > 0`, the total length, and the XOR
checksum. It decodes every sample (angle interpolated between FSA and LSA),
counts laps when `CT & 1` is set, splits valid vs zero returns, tracks the
range limits, and keeps the last packet's decoded points in memory for future
use. Sequence gaps, duplicates, old packets, invalid frames, and checksum
failures are counted. The UDP receive buffer is 1024 bytes so a maximum
255-point packet fits.

A reset tick packet (type `0x02`) clears the IMU and lidar statistics and
sequence trackers together with the wheel state. The individual `imu reset`
and `lidar reset` commands clear only their own module.

## Odometry reports back to the Mac

The firmware also answers the Mac's source address and UDP port with a 29-byte
odometry report every 10 ms (100 Hz). Accepted wheel ticks feed a differential
drive odometry pose (0.0336 m wheel radius, 0.1252 m track, 440 ticks per
revolution). Reset packets clear the pose and pending ticks. The report format:

| Bytes | Meaning |
| --- | --- |
| 0–3 | Odometry sequence, unsigned 32-bit big-endian |
| 4 | Pack type: `0x03` |
| 5–8 | Odom base x, signed 32-bit millimetres, big-endian |
| 9–12 | Odom base y, signed 32-bit millimetres, big-endian |
| 13–16 | Heading, signed 32-bit millidegrees, big-endian |
| 17–20 | Receiver next expected tick sequence (echo) |
| 21–24 | Lost tick packets (echo) |
| 25–28 | Duplicate tick packets (echo) |

Wi-Fi power save is disabled after association so outbound report timing stays
steady. The board also exposes `odom stats` to inspect the current pose,
pending ticks, next sequence, sent count, and send errors.

## Build with Docker

From the repository root:

```bash
./firmware/esp32s3/docker-west.sh build
```

The script mounts both the bench and `Documents/zephyr-lts` into the existing
`zephyr-dev-lts:latest` image. All `west` commands run inside Docker.

To rebuild that image from the tracked Docker files in this repo:

```bash
./docker/zephyr-lts/build-image.sh
```

`build-image.sh` reads `Dockerfile`, `entrypoint.sh`, and `sdk-env.sh` from
`docker/zephyr-lts/`, and takes `requirements*.txt` from the Zephyr workspace in
`ZEPHYR_LTS` (default `~/Documents/zephyr-lts`). Override the image tag with
`ZEPHYR_IMAGE`:

```bash
ZEPHYR_IMAGE=zephyr-dev-lts:test ./docker/zephyr-lts/build-image.sh
```

For the connected COM/UART adapter, use the host-side RFC 2217 bridge:

```bash
./firmware/esp32s3/flash-com.sh
```

The default adapter is `/dev/cu.usbmodem5AF71036361`. Override it with
`ESP_SERIAL_PORT=/dev/cu.usbmodem...` if your adapter enumerates differently.
Docker Desktop cannot directly attach a macOS `/dev/cu.*` device.

The app uses `esp32s3_devkitc/esp32s3/procpu` plus `app.overlay` for the N16R8
module's 16 MB flash. PSRAM is disabled because this firmware does not need it.
Zephyr 3.7.2 can lose Wi-Fi reception when octal PSRAM is enabled on this chip.

## Wi-Fi

For a shell-only connection, leave the SSID empty. Open the board console and
run:

```text
wifi connect "your-network" 0 "your-password"
```

Channel `0` means any channel. The firmware starts DHCP automatically and logs
its IPv4 address. It also prints the address when DHCP binds.

For automatic connection, copy `wifi.conf.example` to `wifi.conf`, fill in the
credentials, and pass the overlay to the build:

```bash
./firmware/esp32s3/docker-west.sh build --pristine -- -DEXTRA_CONF_FILE=/bench/firmware/esp32s3/wifi.conf
```

`wifi.conf` is ignored by git. Do not commit network credentials.

## Verify events

On the board console:

```text
encoder stats
```

The wheel columns are direction, net ticks, received events, handled semaphore
events, and pending semaphore count. `received` should equal `handled + pending`
after the consumers catch up.

The `sequence` line shows `last`, `next`, `lost`, `duplicate`, `out_of_order`,
and `resets`. `encoder reset` also clears all statistics manually.

```text
odom stats
```

Shows the current odometry pose (`x_mm`, `y_mm`, `heading_mdeg`), pending left
and right ticks, next odometry sequence, sent count, and send errors.

```text
imu stats
imu reset
lidar stats
lidar latest
lidar reset
```

`imu stats` prints accepted frames by type, invalid packets, the sequence
line, and the latest values: accel in milli-g, gyro in centi-deg/s, quaternion
in milli-units, and Euler angles in milli-radians. `lidar stats` prints packet,
sample and lap counts, invalid and checksum failures, the sequence line, valid
and zero returns, the distance range, and the last packet header.
`lidar latest` prints the last packet and its first up to eight decoded points
(angle in centi-degrees, distance in millimetres, intensity, flag).

Run the Mac side with the address printed by the board:

```bash
uv run python bench.py --headless --demo --real-time \
  --speed-max 0.15 --yaw-max 0.45 --udp 192.168.0.201:5005
```

Or use the Filament viewer:

```bash
uv run python bench.py --udp 192.168.0.201:5005
```

The Mac emits one datagram for every tick boundary crossed during each MuJoCo
physics step. It supports forward, reverse, and multiple ticks in one step.

Run the native parser tests (encoder, odometry, IMU, and lidar tests):

```bash
docker run --rm \
  -v "$PWD:/bench" \
  -v "$HOME/Documents/zephyr-lts:/work" \
  zephyr-dev-lts:latest bash -lc \
  'cd /work/zephyrproject && west build --pristine \
    --board native_sim/native/64 \
    --build-dir /bench/firmware/esp32s3/build-parser-tests \
    /bench/firmware/esp32s3/tests && \
    /bench/firmware/esp32s3/build-parser-tests/zephyr/zephyr.exe'
```

Verified on the connected board over Wi-Fi on 2.4 GHz channel 11:
DHCP address `192.168.0.201`. The seven-byte demo delivered 2,684 of 2,684
events, with `received == handled`, `lost=0`, `duplicate=0`,
`out_of_order=0`, and `invalid_packets=0`. A direct reset cleared every wheel
and semaphore counter. Intentional fault injection reported `lost=2`,
`duplicate=1`, and `out_of_order=1` without extra semaphore releases.

PSRAM must remain disabled with this Zephyr 3.7.2 setup; enabling octal PSRAM
made scans return zero APs. The full-speed demo can still lose packets under
load. Reset is sent once before ticks; UDP does not guarantee that the reset
itself arrives, and a delayed reset can clear a newer run's statistics.
