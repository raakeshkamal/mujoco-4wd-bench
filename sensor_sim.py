"""MuJoCo simulation of the Yahboom 6-axis IMU and YDLIDAR T-mini Plus.

Both sensors sit on the real top-plate holes from the CAD:
    imu_site    (-0.0039, 0.0000, 0.052) m   (middle plate hole)
    lidar_site  (+0.0991, 0.0000, 0.070) m   (front plate hole, scan plane)

The output follows the measured hardware behaviour:
    IMU   raw, quaternion, and Euler frames at 25 Hz each (75 frames/s)
          accel +/-16 g and gyro +/-2000 deg/s as int16, gyro deadband
          zeroing when still, 6-axis complementary attitude filter with
          a small negative yaw drift, quaternion norm ~0.9985.
    lidar 4000 samples/s on a 360 degree plane rotating at 6 Hz, grouped
          into 39-point packets and a one-point lap-start packet, 14-bit
          millimetre distances, 8-bit intensity, 2-bit flags, XOR checksum,
          range noise and a configurable no-return fraction (default 0.25).
"""

from __future__ import annotations

import math
import random
import struct

import mujoco
import numpy as np

import sensor_udp


def _require(model, objtype, name: str) -> int:
    index = int(mujoco.mj_name2id(model, objtype, name))
    if index < 0:
        raise ValueError(f"missing {name}")
    return index


def _normalize_quat(q):
    norm = math.sqrt(sum(v * v for v in q))
    if norm <= 0.0:
        raise ValueError("zero quaternion")
    return tuple(v / norm for v in q)


def _quat_multiply(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def _quat_conjugate(q):
    return (q[0], -q[1], -q[2], -q[3])


def _quat_rotate(q, v):
    """Rotate a 3-vector by a unit quaternion (w, x, y, z)."""
    w, x, y, z = q
    vx, vy, vz = v
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )


def _rotation_vector_quat(rotvec):
    angle = math.sqrt(sum(v * v for v in rotvec))
    if angle < 1e-12:
        return (1.0, 0.0, 0.0, 0.0)
    scale = math.sin(angle / 2.0) / angle
    return (
        math.cos(angle / 2.0),
        rotvec[0] * scale,
        rotvec[1] * scale,
        rotvec[2] * scale,
    )


def quat_to_euler(q) -> tuple[float, float, float]:
    """Roll, pitch, yaw in radians from a (w, x, y, z) quaternion."""
    w, x, y, z = q
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


class ImuSimulator:
    """Simulated Yahboom 6-axis AHRS module at the imu_site."""

    RATE_HZ = 25.0
    PERIOD_S = 1.0 / RATE_HZ

    # Measured stationary noise on the real board (grams, per axis).
    ACCEL_NOISE_G = (0.00044, 0.00041, 0.00078)
    GYRO_NOISE_DPS = 0.05
    GYRO_DEADBAND_DPS = 1.0
    # Measured steady yaw drift after settling: -0.635 deg/min.
    YAW_DRIFT_DPS = -0.635 / 60.0
    # The real board's quaternion is slightly non-unit (0.9983-0.9988).
    QUAT_NORM_SCALE = 0.9985
    # Complementary filter gain pulling roll/pitch toward gravity.
    GRAVITY_GAIN = 1.0

    def __init__(self, model, rng_seed: int = 1):
        accel_id = _require(model, mujoco.mjtObj.mjOBJ_SENSOR, "imu_accel")
        gyro_id = _require(model, mujoco.mjtObj.mjOBJ_SENSOR, "imu_gyro")
        quat_id = _require(model, mujoco.mjtObj.mjOBJ_SENSOR, "imu_quat")
        self._accel_adr = int(model.sensor_adr[accel_id])
        self._gyro_adr = int(model.sensor_adr[gyro_id])
        self._quat_adr = int(model.sensor_adr[quat_id])
        self._rng = random.Random(rng_seed)
        self._q_est = (1.0, 0.0, 0.0, 0.0)
        self._accum = 0.0
        self.frames = 0
        self.cycles = 0

    def reset(self, data) -> None:
        quat = tuple(float(v) for v in data.sensordata[self._quat_adr:self._quat_adr + 4])
        self._q_est = _normalize_quat(quat)
        self._accum = 0.0
        self.frames = 0
        self.cycles = 0

    def step(self, data, dt: float) -> list[tuple[int, bytes]]:
        """Advance internal timing and return [(function, payload)] frames."""
        self._accum += dt
        frames: list[tuple[int, bytes]] = []
        while self._accum >= self.PERIOD_S - 1e-12:
            self._accum -= self.PERIOD_S
            frames.extend(self._produce(data, self.PERIOD_S))
        return frames

    def _produce(self, data, dt: float) -> list[tuple[int, bytes]]:
        sensordata = data.sensordata
        accel_true = tuple(
            float(v) for v in sensordata[self._accel_adr:self._accel_adr + 3]
        )
        gyro_true = tuple(
            float(v) for v in sensordata[self._gyro_adr:self._gyro_adr + 3]
        )

        # Raw accelerometer: +/-16 g as int16 with measured noise.
        accel_raw = []
        for axis, value_m_s2 in enumerate(accel_true):
            measured_g = value_m_s2 / 9.81 + self._rng.gauss(
                0.0, self.ACCEL_NOISE_G[axis]
            )
            accel_raw.append(sensor_udp.accel_g_to_raw(measured_g))

        # Raw gyroscope: +/-2000 deg/s as int16, zeroed below the deadband.
        gyro_dps = tuple(math.degrees(value) for value in gyro_true)
        noisy_dps = [
            value + self._rng.gauss(0.0, self.GYRO_NOISE_DPS)
            for value in gyro_dps
        ]
        if max(abs(value) for value in noisy_dps) < self.GYRO_DEADBAND_DPS:
            gyro_raw = [0, 0, 0]
        else:
            gyro_raw = [sensor_udp.gyro_dps_to_raw(value) for value in noisy_dps]

        frames: list[tuple[int, bytes]] = []
        frames.append(
            (
                sensor_udp.IMU_FUNCTION_RAW,
                struct.pack(
                    "<9h",
                    accel_raw[0],
                    accel_raw[1],
                    accel_raw[2],
                    gyro_raw[0],
                    gyro_raw[1],
                    gyro_raw[2],
                    0,
                    0,
                    0,
                ),
            )
        )

        # 6-axis complementary filter: integrate gyro, pull roll/pitch to
        # gravity. No magnetometer, so yaw is free to drift.
        accel_measured = tuple(
            sensor_udp.accel_raw_to_g(raw) * 9.81 for raw in accel_raw
        )
        norm = math.sqrt(sum(v * v for v in accel_measured))
        q = self._q_est
        if norm > 1e-6:
            a_meas = tuple(v / norm for v in accel_measured)
            v_est = _quat_rotate(_quat_conjugate(q), (0.0, 0.0, 1.0))
            # Body rate that rotates the estimated up vector toward the
            # measured gravity direction (a x v_est).
            correction = (
                a_meas[1] * v_est[2] - a_meas[2] * v_est[1],
                a_meas[2] * v_est[0] - a_meas[0] * v_est[2],
                a_meas[0] * v_est[1] - a_meas[1] * v_est[0],
            )
        else:
            correction = (0.0, 0.0, 0.0)

        bias_z = math.radians(self.YAW_DRIFT_DPS)
        omega = (
            gyro_true[0] + self.GRAVITY_GAIN * correction[0],
            gyro_true[1] + self.GRAVITY_GAIN * correction[1],
            gyro_true[2] + bias_z + self.GRAVITY_GAIN * correction[2],
        )
        dq = _rotation_vector_quat((omega[0] * dt, omega[1] * dt, omega[2] * dt))
        q = _normalize_quat(_quat_multiply(q, dq))
        self._q_est = q

        scaled = tuple(value * self.QUAT_NORM_SCALE for value in q)
        frames.append(
            (sensor_udp.IMU_FUNCTION_QUATERNION, struct.pack("<4f", *scaled))
        )
        roll, pitch, yaw = quat_to_euler(q)
        frames.append(
            (
                sensor_udp.IMU_FUNCTION_EULER,
                struct.pack("<3f", roll, pitch, yaw),
            )
        )
        self.cycles += 1
        self.frames += 3
        return frames


class LidarSimulator:
    """Simulated YDLIDAR T-mini Plus (12 m) at the lidar_site."""

    RATE_HZ = 6.0
    SAMPLE_RATE_HZ = 4000.0
    PACKET_POINTS = 39
    MIN_RANGE_M = 0.05
    MAX_RANGE_M = 12.0
    # Measured MAD 1.5 mm on still surfaces -> sigma about 2.2 mm.
    RANGE_NOISE_SIGMA_M = 0.0022
    DROPOUT = 0.25
    LIVE_INTENSITY = 206.0
    DEAD_INTENSITY = 132.0
    INTENSITY_SIGMA = 22.0
    # CT for the lap-start packet: (freq * 10) << 1 | start flag.
    _LAP_METADATA_CT = {1: 0x40, 2: 0x00, 3: 0x00, 4: 0x42, 5: 0x02}

    def __init__(self, model, dropout: float = DROPOUT, rng_seed: int = 1):
        if not 0.0 <= dropout <= 1.0:
            raise ValueError(f"dropout must be between 0 and 1: {dropout}")
        self._site_id = _require(model, mujoco.mjtObj.mjOBJ_SITE, "lidar_site")
        self.dropout = float(dropout)
        self._rng = random.Random(rng_seed)
        self._geomgroup = np.zeros(6, dtype=np.uint8)
        self._geomgroup[3] = 1  # collision boxes only (walls, racks, cart)
        self._lap_start_ct = (
            ((int(round(self.RATE_HZ * 10.0)) << 1) | 1) & 0xFF
        )
        self.reset()

    def reset(self) -> None:
        self._sample_accum = 0.0
        self._sample_index = 0
        self._current_lap = -1
        self._lap_position = 0
        self._pending: list[tuple[float, int, int]] = []
        self.laps = 0
        self.packets = 0
        self.samples = 0

    def step(self, model, data, dt: float) -> list[bytes]:
        """Advance internal timing and return point packet bodies."""
        self._sample_accum += self.SAMPLE_RATE_HZ * dt
        count = int(math.floor(self._sample_accum + 1e-9))
        self._sample_accum -= count
        if count <= 0:
            return []

        start_index = self._sample_index
        samples_meta = []
        for offset in range(count):
            index = start_index + offset
            angle = (index * 360.0 * self.RATE_HZ / self.SAMPLE_RATE_HZ) % 360.0
            lap = int(index * self.RATE_HZ / self.SAMPLE_RATE_HZ)
            samples_meta.append((lap, angle))
        self._sample_index += count

        point = np.array(
            data.site_xpos[self._site_id], dtype=np.float64, copy=True
        )
        vectors = np.empty(3 * count, dtype=np.float64)
        for index, (_, angle) in enumerate(samples_meta):
            radians = math.radians(angle)
            vectors[3 * index] = math.cos(radians)
            vectors[3 * index + 1] = -math.sin(radians)
            vectors[3 * index + 2] = 0.0
        geomid = np.full(count, -1, dtype=np.int32)
        dist = np.zeros(count, dtype=np.float64)
        mujoco.mj_multiRay(
            model,
            data,
            point,
            vectors,
            self._geomgroup,
            True,
            -1,
            geomid,
            dist,
            None,
            count,
            self.MAX_RANGE_M,
        )

        emitted: list[bytes] = []
        for index, (lap, angle) in enumerate(samples_meta):
            hit = float(dist[index]) if geomid[index] >= 0 else None
            distance_mm, intensity = self._measure(hit)
            emitted.extend(self._feed(lap, angle, distance_mm, intensity))
        return emitted

    def _measure(self, hit_m: float | None) -> tuple[int, int]:
        is_live = (
            hit_m is not None
            and self.MIN_RANGE_M <= hit_m <= self.MAX_RANGE_M
            and self._rng.random() >= self.dropout
        )
        if not is_live:
            intensity = int(round(self._rng.gauss(self.DEAD_INTENSITY, 12.0)))
            return 0, max(1, min(255, intensity))
        distance = hit_m + self._rng.gauss(0.0, self.RANGE_NOISE_SIGMA_M)
        distance_mm = int(round(distance * 1000.0))
        distance_mm = max(50, min(12000, distance_mm))
        intensity = int(round(self._rng.gauss(self.LIVE_INTENSITY, self.INTENSITY_SIGMA)))
        return distance_mm, max(1, min(255, intensity))

    def _feed(self, lap: int, angle: float, distance_mm: int, intensity: int) -> list[bytes]:
        self.samples += 1
        emitted: list[bytes] = []
        if lap != self._current_lap:
            if self._pending:
                emitted.append(self._flush_data_packet())
            self._current_lap = lap
            self._lap_position = 1
            self.laps += 1
            body = sensor_udp.encode_lidar_body(
                self._lap_start_ct,
                angle,
                angle,
                [(distance_mm, intensity, 0)],
            )
            self.packets += 1
            emitted.append(body)
            return emitted
        self._pending.append((angle, distance_mm, intensity))
        if len(self._pending) >= self.PACKET_POINTS:
            emitted.append(self._flush_data_packet())
        return emitted

    def _flush_data_packet(self) -> bytes:
        angle0 = self._pending[0][0]
        angle1 = self._pending[-1][0]
        ct = self._LAP_METADATA_CT.get(self._lap_position, 0x00)
        body = sensor_udp.encode_lidar_body(
            ct,
            angle0,
            angle1,
            [(distance, intensity, 0) for _, distance, intensity in self._pending],
        )
        self._lap_position += 1
        self._pending = []
        self.packets += 1
        return body


def emit_sensor_events(udp_sender, imu_sim, lidar_sim, model, data, dt: float) -> None:
    """Step both simulators and send any due frames through the UDP sender."""
    if udp_sender is None or not udp_sender.enabled:
        return
    if imu_sim is not None:
        for function, payload in imu_sim.step(data, dt):
            udp_sender.emit_imu(function, payload)
    if lidar_sim is not None:
        for body in lidar_sim.step(model, data, dt):
            udp_sender.emit_lidar(body)
