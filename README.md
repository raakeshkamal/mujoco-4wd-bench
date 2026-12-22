# 4WD Arduino buggy — native MuJoCo bench

Native macOS MuJoCo bench. The Zephyr firmware builds and flashes through Docker.
No ROS 2, Gazebo, or VNC.

**Robot:** 4WD Arduino buggy converted from its STEP CAD to STL.
**World:** a miniature market aisle scaled 0.35× to fit the 25.7 cm buggy,
built with CC0 Poly Haven models/textures.
**Viewer:** the new MuJoCo **Filament** renderer draws each frame into an RGB
buffer, shown in a pygame window with the HUD drawn in pygame. The original
full-geometry meshes are still used.
**Preview:** `docs/preview.jpg`

## Run

```bash
cd ~/Documents/mujoco-4wd-bench

# Xbox pad + Filament viewer (pygame window)
uv run python bench.py

# scripted 8.1 s drive (forward, left arc, spin right, right arc)
uv run python bench.py --demo

# headless physics check
uv run python bench.py --headless --demo
```

## Controls

- `W` / `S`: forward / back
- `A` / `D`: turn left / right (skid steer)
- Left mouse drag: orbit camera
- Mouse wheel: zoom camera
- `R`: reset camera. `Esc`: quit.

Wired Xbox pad also works:

- Left stick Y: forward / back
- Right stick X: turn right / left (skid steer)
- Deadzone 0.12. Hot-plug scanning is on.

If axis numbers differ on your pad:

```bash
uv run python bench.py --left-axis 1 --right-axis 2
# optional: --flip-left --flip-right --deadzone 0.12
#           --speed-max 0.60  --yaw-max 1.80
```

The HUD shows commanded speed and yaw rate, the physics map pose (x, y,
heading), and the ESP32-reported odometry pose (x, y, heading). The odometry line
reads `waiting for ESP32 odometry` until the board sends its first report.
Window options: `--width 1280 --height 720`,
`--fps-limit 60` (0 = uncapped, default), `--no-shadows`, `--no-reflections`.
The default Filament window was measured at **~59–62 fps** (16–17 ms/frame) at
1280×720 with all 1.45M triangles, shadows, reflections and HUD enabled;
turning off shadows/reflections can add more headroom.

## Encoders / ESP32-S3 UDP link

Encoder resolution is `440 ticks/wheel rev` (11 PPR × 40:1 gearbox × 1× decode).
Each MuJoCo physics step checks the absolute wheel angles and emits one UDP
datagram for every tick boundary crossed. There is no fixed 50 Hz packet rate.

Each datagram is exactly seven bytes. The common header is sequence first,
then pack type:

```text
bytes 0-3: global sequence, unsigned 32-bit big-endian
byte 4: pack type (0x01=encoder tick, 0x02=reset)
byte 5: wheel ID (0=FL, 1=FR, 2=RL, 3=RR)
byte 6: signed direction (0x01=forward, 0xff=reverse)
```

The sender emits a reset packet at the start of each run. Reset clears all
ESP32 wheel, semaphore, invalid-packet, and sequence statistics. The first
tick after reset uses sequence `1`. Missing sequence numbers are counted as
lost packets; duplicate and late packets are rejected.

## Two-way UDP: ESP32 odometry back to the Mac

The ESP32 answers the Mac's source address and UDP port. It keeps a wheel
tick odometry pose and sends a report every 10 ms (100 Hz). Each report is
29 bytes:

```text
bytes 0-3: odometry sequence, uint32 big-endian
byte 4: pack type 0x03 (odometry)
bytes 5-8: odom base x, int32 millimetres, big-endian
bytes 9-12: odom base y, int32 millimetres, big-endian
bytes 13-16: heading, int32 millidegrees, big-endian
bytes 17-20: ESP32 next expected tick sequence (echo)
bytes 21-24: ESP32 lost tick packets (echo)
bytes 25-28: ESP32 duplicate tick packets (echo)
```

The Mac keeps its UDP socket open for replies. It rejects old or duplicate
odometry sequences, counts gaps, and displays the newest reported pose in the
HUD. Every odometry packet carries the full pose, so a lost report is replaced
by the next one 10 ms later. A reset tick packet clears the ESP32 odometry pose
and its pending ticks for the new run.

## Simulated sensors over the same UDP link

The bench also simulates the two sensors from the real buggy, at the CAD plate
hole positions in the chassis frame:

- `imu_site` at `(-0.0039, 0.0000, 0.052)` m — the middle plate hole.
- `lidar_site` at `(+0.0991, 0.0000, 0.070)` m — the front plate hole, scan
  plane level. The scan plane clears the wheel tops (0.0672 m).

When `--udp` is set, two extra streams share the socket. Each stream has its
own sequence counter, so the encoder tick sequence stays untouched:

```text
byte 0-3: stream sequence, uint32 big-endian
byte 4: pack type (0x04 = IMU, 0x05 = lidar)
byte 5.. sensor payload
```

### IMU stream (type 0x04)

Matches the Yahboom 6-axis module at 25 Hz per frame type (75 frames/s).
Byte 5 is the function code, then that frame's payload, little-endian:

```text
0x04  9 x int16: accel xyz, gyro xyz, mag xyz
        accel_g  = raw * 16 / 32767
        gyro_dps = raw * 2000 / 32767
0x16  4 x float32: quaternion w, x, y, z (norm ~0.9985)
0x26  3 x float32: roll, pitch, yaw in radians
```

Frames cycle raw, quaternion, Euler. The simulation includes the measured
accelerometer noise, gyro deadband zeroing when still, a 6-axis complementary
filter, and about `-0.635 deg/min` yaw drift. Magnetometer slots stay zero.

### Lidar stream (type 0x05)

Matches the T-mini Plus at 4000 samples/s on a 360° plane at 6 Hz. Bytes 5.. are
one real point packet, untouched:

```text
AA 55  CT  LSN  FSA(2 LE)  LSA(2 LE)  CS(2 LE)  Si(3) * LSN
Si = intensity, dlow, dhigh
distance_mm = (dhigh << 6) | (dlow >> 2)    (0 = no return)
flag = dlow & 3
```

Every revolution starts with a one-point zero packet (`CT & 1 = 1`, at 6 Hz
`CT = 0x79`), then 39-point data packets, with the same CT metadata order as
the real unit (customer version, health, hardware/firmware). Range noise sigma
is 2.2 mm and the default no-return fraction is 0.25, matching the measurements.

Options: `--no-imu`, `--no-lidar`, `--lidar-dropout 0.25`.
The ESP32-S3 firmware decodes both sensor streams with their own sequence
trackers and exposes `imu stats`, `imu reset`, `lidar stats`, `lidar latest`,
and `lidar reset` on the shell. A reset tick clears sensor statistics too.
See `docs/tmini-plus-protocol.html` for an interactive byte-level explainer.

Run the paced hardware demo after the ESP32-S3 prints its DHCP address:

```bash
uv run python bench.py --headless --demo --real-time \
  --speed-max 0.15 --yaw-max 0.45 --udp 192.168.0.201:5005
```

`--real-time` paces simulated time against wall-clock time in headless mode.
Without it, headless mode runs as fast as the CPU allows and can overflow UDP
receive queues.

The Filament viewer now runs physics in a worker thread at the model timestep.
The main thread handles pygame and rendering. Each rendered frame receives a
private `MjData` copy, so rendering cannot modify live physics state or change
the demo command history. The viewer is real-time by default and does not create
catch-up UDP bursts after slow frames. Tests at 60 fps and 2 fps produced the
same 2,684-tick sequence and final robot state.

The speed and yaw values scale the scripted demo; defaults preserve the original
demo. Full-speed demo traffic can still lose packets.

Run the local protocol tests:

```bash
uv run python -m unittest discover -s tests -v
```

The actual Zephyr C parser also has native tests for malformed packets,
sequence gaps, duplicates, old packets, and full reset clearing. See
`firmware/esp32s3/tests/` and the firmware README for the Docker test command.

The Zephyr receiver is in `firmware/esp32s3/`. See its README for the Docker
build, Wi-Fi configuration, and `encoder stats` verification command.

## Model + world

- Robot source: `4WD arduino buggy.stp` (44 named components, 60 solids).
  Original copied to `assets/buggy_4wd/cad/`.
- `tools/convert_buggy_step.py` reads the STEP with OpenCASCADE, uses the
  component names to separate chassis, 4 wheels, 4 gearbox motors, standoffs,
  mounts and fasteners; tessellates at 0.3 mm / 0.3 rad; splits wheels into
  tire/rim; decimates and writes binary STL to `assets/buggy_4wd/assets/car/`.
- Dimensions from the CAD: 257 × 150 × 67 mm; 67 mm wheels; 117 mm wheelbase;
  125 mm track. Collision is a body box + four cylinders. Chassis mass 0.45 kg,
  wheel mass 0.055 kg.
- `tools/build_scene.py` generates `assets/buggy_4wd/bench.xml` with the robot
  and the scaled market aisle (racks, products, floor tiles, walls, sign,
  lights).
- World assets are CC0 Poly Haven models and textures: worn metal rack,
  cardboard box, wooden crate, plastic crate, cheese box, food cans, wine
  bottles, cleaner bottle, bananas, apple, storage cart, floor tile texture,
  painted plaster wall texture, plus a locally generated market sign.

## Layout

- `bench.py` — pad input, skid-steer control, physics loop, HUD, UDP tick events.
- `encoder_udp.py` — tick-boundary detection, seven-byte tick datagrams, and
  the 29-byte ESP32 odometry receiver.
- `sensor_udp.py` — type-0x04 IMU and type-0x05 lidar packet codecs.
- `sensor_sim.py` — MuJoCo IMU and lidar simulators at the plate holes.
- `docs/tmini-plus-protocol.html` — interactive lidar and IMU protocol page.
- `tests/test_sensors.py` — sensor codecs, rate, drift, and lap-structure tests.
- `firmware/esp32s3/` — Zephyr UDP receiver, four semaphore consumers, and the
  100 Hz odometry report sender.
- `docker/zephyr-lts/` — tracked Docker files for `zephyr-dev-lts:latest` and
  `build-image.sh` to rebuild it (`ZEPHYR_LTS` defaults to `~/Documents/zephyr-lts`).
- `docker/zephyr-4.5-amp/` — second Docker setup (`zephyr-dev-4.5-amp:latest`)
  for Zephyr 4.5.1 with octal PSRAM + Wi-Fi and dual-core AMP (`~/Documents/zephyr-4.5`,
  SDK `1.0.1`). See `docker/zephyr-4.5-amp/README.md`.
- `assets/buggy_4wd/bench.xml` — generated scene.
- `assets/buggy_4wd/cad/4WD arduino buggy.stp` — source CAD.
- `assets/buggy_4wd/assets/car/` — buggy STL groups.
- `assets/buggy_4wd/assets/world/` — scaled market aisle assets.
- `tools/convert_buggy_step.py` — STEP → STL converter.
- `tools/build_scene.py` — scene generator.
- `pyproject.toml`, `uv.lock` — Python 3.12 env (mujoco, pygame-ce, pyserial).
- `tests/` — protocol, direction, multi-tick, demo-limit, and worker snapshot tests.

## Notes

- Torque speed loop per wheel: `tau = clip(0.035 * (target - qvel), ±0.06)`.
  Wheel friction 0.35, floor 0.40 so skid steering works without tipping.
- Headless demo result: 8.1 s, final `x=1.03 m, y=-0.26 m, yaw=-1.12 rad`,
  max wheel speed 11.51 rad/s → 806 Hz encoder, max tilt 0.12°.
- The Filament viewer runs from `uv run python bench.py`. `--headless` runs the
  same physics without a window.
