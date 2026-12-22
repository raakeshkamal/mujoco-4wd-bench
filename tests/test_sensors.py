import math
import socket
import struct
import unittest

import mujoco
import numpy as np

import sensor_udp
from encoder_udp import UdpEventSender
from sensor_sim import (
    ImuSimulator,
    LidarSimulator,
    emit_sensor_events,
    quat_to_euler,
)

MODEL_PATH = "assets/buggy_4wd/bench.xml"


class ImuPacketTests(unittest.TestCase):
    def test_raw_packet_layout_and_roundtrip(self):
        packet = sensor_udp.encode_imu_raw(
            0x01020304, (-411, -1814, -923), (10, -20, 30)
        )
        self.assertEqual(len(packet), 24)
        self.assertEqual(packet[:4], b"\x01\x02\x03\x04")
        self.assertEqual(packet[4], sensor_udp.PACK_TYPE_IMU)
        self.assertEqual(packet[5], sensor_udp.IMU_FUNCTION_RAW)
        self.assertEqual(packet[6:8], struct.pack("<h", -411))
        parsed = sensor_udp.parse_imu_packet(packet)
        self.assertEqual(parsed.sequence, 0x01020304)
        self.assertEqual(parsed.function, sensor_udp.IMU_FUNCTION_RAW)
        self.assertEqual(
            parsed.values, (-411, -1814, -923, 10, -20, 30, 0, 0, 0)
        )

    def test_quaternion_packet_layout(self):
        values = (0.5290, -0.8323, 0.1536, 0.0209)
        packet = sensor_udp.encode_imu_quaternion(7, values)
        self.assertEqual(len(packet), 22)
        self.assertEqual(packet[4], sensor_udp.PACK_TYPE_IMU)
        self.assertEqual(packet[5], sensor_udp.IMU_FUNCTION_QUATERNION)
        self.assertEqual(packet[6:10], struct.pack("<f", 0.5290))
        parsed = sensor_udp.parse_imu_packet(packet)
        self.assertEqual(parsed.sequence, 7)
        for got, expected in zip(parsed.values, values):
            self.assertAlmostEqual(got, expected, places=5)

    def test_euler_packet_layout_is_radians(self):
        values = (-2.0304, 0.1985, -0.2406)
        packet = sensor_udp.encode_imu_euler(8, values)
        self.assertEqual(len(packet), 18)
        self.assertEqual(packet[4], sensor_udp.PACK_TYPE_IMU)
        self.assertEqual(packet[5], sensor_udp.IMU_FUNCTION_EULER)
        parsed = sensor_udp.parse_imu_packet(packet)
        self.assertEqual(parsed.sequence, 8)
        for got, expected in zip(parsed.values, values):
            self.assertAlmostEqual(got, expected, places=5)

    def test_scaling_matches_measured_ranges(self):
        self.assertAlmostEqual(
            sensor_udp.accel_raw_to_g(32767), 16.0, places=6
        )
        self.assertAlmostEqual(
            sensor_udp.gyro_raw_to_dps(32767), 2000.0, places=6
        )
        self.assertEqual(sensor_udp.accel_g_to_raw(1.0), 2048)
        self.assertEqual(sensor_udp.gyro_dps_to_raw(2000.0), 32767)
        self.assertEqual(sensor_udp.accel_g_to_raw(100.0), 32767)
        self.assertEqual(sensor_udp.accel_g_to_raw(-100.0), -32768)

    def test_rejects_bad_packets(self):
        with self.assertRaises(ValueError):
            sensor_udp.encode_imu_raw(0, (32768, 0, 0), (0, 0, 0))
        with self.assertRaises(ValueError):
            sensor_udp.encode_imu_raw(-1, (0, 0, 0), (0, 0, 0))
        with self.assertRaises(ValueError):
            sensor_udp.encode_imu_quaternion(0, (1.0, math.nan, 0.0, 0.0))
        with self.assertRaises(ValueError):
            sensor_udp.encode_imu_euler(0, (0.0, 0.0))
        with self.assertRaises(ValueError):
            sensor_udp.encode_imu_packet(
                0, sensor_udp.IMU_FUNCTION_QUATERNION, b"\x00" * 12
            )
        with self.assertRaises(ValueError):
            sensor_udp.encode_imu_packet(0, 0x99, b"\x00" * 12)
        with self.assertRaises(ValueError):
            sensor_udp.parse_imu_packet(b"\x00" * 6)
        bad = bytearray(
            sensor_udp.encode_imu_euler(0, (0.0, 0.0, 0.0))
        )
        bad[4] = 0x05
        with self.assertRaises(ValueError):
            sensor_udp.parse_imu_packet(bytes(bad))


class LidarPacketTests(unittest.TestCase):
    def test_angle_encoding(self):
        self.assertEqual(sensor_udp.encode_lidar_angle(0.0), 0x0001)
        self.assertEqual(sensor_udp.encode_lidar_angle(90.0), 0x2D01)
        self.assertEqual(sensor_udp.encode_lidar_angle(10.0), 0x0501)
        self.assertEqual(sensor_udp.decode_lidar_angle(0x2D01), 90.0)
        raw = sensor_udp.encode_lidar_angle(123.456)
        self.assertAlmostEqual(
            sensor_udp.decode_lidar_angle(raw), 123.456, delta=0.01
        )
        # Bit 0 is always the fixed check bit.
        self.assertEqual(raw & 1, 1)
        self.assertEqual(
            struct.pack("<H", 0x2D01), b"\x01\x2d"
        )

    def test_distance_and_flag_encoding(self):
        self.assertEqual(sensor_udp.encode_lidar_distance(1200, 0), (0xC0, 0x12))
        self.assertEqual(sensor_udp.encode_lidar_distance(0, 0), (0x00, 0x00))
        self.assertEqual(sensor_udp.encode_lidar_distance(0, 2), (0x02, 0x00))
        self.assertEqual(
            sensor_udp.encode_lidar_distance(16383, 3), (0xFF, 0xFF)
        )
        for distance in (0, 1, 50, 1200, 4095, 12000, 16383):
            for flag in range(4):
                dlow, dhigh = sensor_udp.encode_lidar_distance(distance, flag)
                self.assertEqual(
                    sensor_udp.decode_lidar_distance(dlow, dhigh),
                    (distance, flag),
                )
        with self.assertRaises(ValueError):
            sensor_udp.encode_lidar_distance(-1)
        with self.assertRaises(ValueError):
            sensor_udp.encode_lidar_distance(16384)
        with self.assertRaises(ValueError):
            sensor_udp.encode_lidar_distance(10, 4)

    def test_zero_packet_known_bytes(self):
        body = sensor_udp.encode_lidar_body(
            0x79, 0.0, 0.0, [(1480, 0xBA, 0)]
        )
        self.assertEqual(
            body,
            bytes.fromhex("aa557901010001004943ba2017"),
        )
        packet = sensor_udp.encode_lidar_packet(0x01020304, body)
        self.assertEqual(packet[:5], b"\x01\x02\x03\x04\x05")
        parsed = sensor_udp.parse_lidar_packet(packet)
        self.assertEqual(parsed.sequence, 0x01020304)
        self.assertEqual(parsed.ct, 0x79)
        self.assertEqual(parsed.lsn, 1)
        self.assertTrue(parsed.checksum_ok)
        self.assertEqual(parsed.checksum, 0x4349)
        sample = parsed.samples[0]
        self.assertAlmostEqual(sample.angle_deg, 0.0, places=4)
        self.assertEqual(sample.distance_mm, 1480)
        self.assertEqual(sample.intensity, 0xBA)
        self.assertEqual(sample.flag, 0)

    def test_data_packet_roundtrip(self):
        samples = [
            (0, 120, 0),
            (500, 200, 1),
            (1000, 210, 2),
            (16383, 255, 3),
        ]
        body = sensor_udp.encode_lidar_body(0x40, 10.0, 40.0, samples)
        parsed = sensor_udp.parse_lidar_packet(
            sensor_udp.encode_lidar_packet(9, body)
        )
        self.assertTrue(parsed.checksum_ok)
        self.assertEqual(parsed.ct, 0x40)
        self.assertEqual(parsed.lsn, 4)
        self.assertAlmostEqual(parsed.samples[0].angle_deg, 10.0, places=3)
        self.assertAlmostEqual(parsed.samples[-1].angle_deg, 40.0, places=3)
        self.assertAlmostEqual(parsed.samples[1].angle_deg, 20.0, places=2)
        self.assertAlmostEqual(parsed.samples[2].angle_deg, 30.0, places=2)
        for got, (distance, intensity, flag) in zip(parsed.samples, samples):
            self.assertEqual(got.distance_mm, distance)
            self.assertEqual(got.intensity, intensity)
            self.assertEqual(got.flag, flag)

    def test_checksum_rejects_a_flipped_byte(self):
        body = sensor_udp.encode_lidar_body(
            0x00, 0.0, 5.0, [(600, 200, 0), (700, 210, 0)]
        )
        packet = bytearray(sensor_udp.encode_lidar_packet(0, body))
        packet[5 + 10] ^= 0x01  # first sample intensity byte
        parsed = sensor_udp.parse_lidar_packet(bytes(packet))
        self.assertFalse(parsed.checksum_ok)

    def test_rejects_bad_lidar_packets(self):
        with self.assertRaises(ValueError):
            sensor_udp.encode_lidar_body(0x00, 0.0, 0.0, [])
        with self.assertRaises(ValueError):
            sensor_udp.encode_lidar_body(0x00, 0.0, 0.0, [(10, 256, 0)])
        with self.assertRaises(ValueError):
            sensor_udp.encode_lidar_body(0x100, 0.0, 0.0, [(10, 1, 0)])
        body = sensor_udp.encode_lidar_body(0, 0.0, 0.0, [(10, 1, 0)])
        with self.assertRaises(ValueError):
            sensor_udp.encode_lidar_packet(-1, body)
        with self.assertRaises(ValueError):
            sensor_udp.encode_lidar_packet(0, b"\x00" * 13)
        with self.assertRaises(ValueError):
            sensor_udp.parse_lidar_packet(b"\x00" * 20)
        wrong_type = bytearray(sensor_udp.encode_lidar_packet(0, body))
        wrong_type[4] = 0x04
        with self.assertRaises(ValueError):
            sensor_udp.parse_lidar_packet(bytes(wrong_type))


class SensorSenderTests(unittest.TestCase):
    class FakeSocket:
        def __init__(self):
            self.packets = []

        def sendto(self, packet, address):
            self.packets.append((packet, address))
            return len(packet)

    def make_sender(self):
        fake = self.FakeSocket()
        sender = UdpEventSender("unused", sock=fake)
        sender.address = ("127.0.0.1", 5005)
        return sender, fake

    def test_sensor_streams_have_own_sequences(self):
        sender, fake = self.make_sender()
        sender.reset([0.0] * 4)
        self.assertEqual(sender.imu_sequence, 0)
        self.assertEqual(sender.lidar_sequence, 0)

        raw_payload = struct.pack("<9h", 0, 0, 2048, 0, 0, 0, 0, 0, 0)
        self.assertTrue(sender.emit_imu(sensor_udp.IMU_FUNCTION_RAW, raw_payload))
        self.assertTrue(
            sender.emit_imu(
                sensor_udp.IMU_FUNCTION_QUATERNION,
                struct.pack("<4f", 0.9985, 0.0, 0.0, 0.0),
            )
        )
        body = sensor_udp.encode_lidar_body(
            0x79, 0.0, 0.0, [(1000, 200, 0)]
        )
        self.assertTrue(sender.emit_lidar(body))

        step = 2 * math.pi / 440
        self.assertEqual(sender.emit([step * 2.2, 0.0, 0.0, 0.0]), 2)

        imu_packets = [
            sensor_udp.parse_imu_packet(p)
            for p, _ in fake.packets
            if len(p) >= 5 and p[4] == sensor_udp.PACK_TYPE_IMU
        ]
        self.assertEqual([p.sequence for p in imu_packets], [0, 1])
        self.assertEqual(
            [p.function for p in imu_packets],
            [
                sensor_udp.IMU_FUNCTION_RAW,
                sensor_udp.IMU_FUNCTION_QUATERNION,
            ],
        )

        lidar_packets = [
            sensor_udp.parse_lidar_packet(p)
            for p, _ in fake.packets
            if len(p) >= 5 and p[4] == sensor_udp.PACK_TYPE_LIDAR
        ]
        self.assertEqual([p.sequence for p in lidar_packets], [0])
        self.assertTrue(lidar_packets[0].checksum_ok)

        # Encoder tick packets keep their own sequence 1, 2.
        tick_types = [p[4] for p, _ in fake.packets]
        self.assertEqual(tick_types.count(sensor_udp.PACK_TYPE_IMU), 2)
        self.assertEqual(tick_types.count(sensor_udp.PACK_TYPE_LIDAR), 1)
        self.assertEqual(tick_types.count(0x01), 2)
        self.assertEqual(sender.imu_sequence, 2)
        self.assertEqual(sender.lidar_sequence, 1)
        self.assertEqual(sender.sequence, 3)
        self.assertEqual(sender.imu_sent, 2)
        self.assertEqual(sender.lidar_sent, 1)

        sender.reset([0.0] * 4)
        self.assertEqual(sender.imu_sequence, 0)
        self.assertEqual(sender.lidar_sequence, 0)
        self.assertEqual(sender.imu_sent, 0)
        self.assertEqual(sender.lidar_sent, 0)

    def test_send_errors_are_counted_per_stream(self):
        class BrokenSocket:
            def sendto(self, packet, address):
                raise OSError("network down")

        sender = UdpEventSender("unused", sock=BrokenSocket())
        sender.address = ("127.0.0.1", 5005)
        self.assertFalse(
            sender.emit_imu(sensor_udp.IMU_FUNCTION_EULER, b"\x00" * 12)
        )
        self.assertFalse(
            sender.emit_lidar(
                sensor_udp.encode_lidar_body(0, 0.0, 0.0, [(10, 1, 0)])
            )
        )
        self.assertEqual(sender.imu_errors, 1)
        self.assertEqual(sender.lidar_errors, 1)
        self.assertEqual(sender.imu_sequence, 1)
        self.assertEqual(sender.lidar_sequence, 1)

    def test_real_udp_loopback_delivers_both(self):
        receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        receiver.bind(("127.0.0.1", 0))
        receiver.settimeout(0.5)
        port = receiver.getsockname()[1]
        sender = UdpEventSender(f"127.0.0.1:{port}")
        sender.reset([0.0] * 4)
        sender.emit_imu(
            sensor_udp.IMU_FUNCTION_EULER, struct.pack("<3f", 0.1, 0.2, 0.3)
        )
        sender.emit_lidar(
            sensor_udp.encode_lidar_body(0x79, 0.0, 0.0, [(800, 100, 0)])
        )
        try:
            reset = receiver.recvfrom(256)[0]
            self.assertEqual(len(reset), 7)
            self.assertEqual(reset[:5], bytes.fromhex("0000000002"))
            imu = sensor_udp.parse_imu_packet(receiver.recvfrom(256)[0])
            lidar = sensor_udp.parse_lidar_packet(receiver.recvfrom(256)[0])
            self.assertEqual(imu.function, sensor_udp.IMU_FUNCTION_EULER)
            self.assertAlmostEqual(imu.values[2], 0.3, places=5)
            self.assertEqual(lidar.ct, 0x79)
            self.assertTrue(lidar.checksum_ok)
        finally:
            sender.close()
            receiver.close()


class SensorModelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = mujoco.MjModel.from_xml_path(MODEL_PATH)

    def _settled_data(self, steps=200):
        data = mujoco.MjData(self.model)
        mujoco.mj_resetData(self.model, data)
        mujoco.mj_forward(self.model, data)
        for _ in range(steps):
            mujoco.mj_step(self.model, data)
        return data

    def test_sites_sit_in_real_plate_holes(self):
        imu_site = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_SITE, "imu_site"
        )
        lidar_site = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_SITE, "lidar_site"
        )
        self.assertGreaterEqual(imu_site, 0)
        self.assertGreaterEqual(lidar_site, 0)
        np.testing.assert_allclose(
            self.model.site_pos[imu_site], [-0.0039, 0.0, 0.052], atol=1e-6
        )
        np.testing.assert_allclose(
            self.model.site_pos[lidar_site], [0.0991, 0.0, 0.070], atol=1e-6
        )

    def test_imu_sensors_native_values(self):
        data = self._settled_data(300)
        for name, dim in (("imu_accel", 3), ("imu_gyro", 3), ("imu_quat", 4)):
            sensor_id = mujoco.mj_name2id(
                self.model, mujoco.mjtObj.mjOBJ_SENSOR, name
            )
            self.assertGreaterEqual(sensor_id, 0)
            self.assertEqual(int(self.model.sensor_dim[sensor_id]), dim)
        accel_adr = int(
            self.model.sensor_adr[
                mujoco.mj_name2id(
                    self.model, mujoco.mjtObj.mjOBJ_SENSOR, "imu_accel"
                )
            ]
        )
        quat_adr = int(
            self.model.sensor_adr[
                mujoco.mj_name2id(
                    self.model, mujoco.mjtObj.mjOBJ_SENSOR, "imu_quat"
                )
            ]
        )
        accel = data.sensordata[accel_adr:accel_adr + 3]
        self.assertAlmostEqual(accel[2], 9.81, delta=0.08)
        self.assertLess(abs(accel[0]), 0.05)
        self.assertLess(abs(accel[1]), 0.05)
        quat = data.sensordata[quat_adr:quat_adr + 4]
        self.assertAlmostEqual(quat[0], 1.0, delta=1e-4)
        self.assertLess(np.max(np.abs(quat[1:])), 1e-4)


class ImuSimulatorTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = mujoco.MjModel.from_xml_path(MODEL_PATH)
        cls.data = mujoco.MjData(cls.model)
        mujoco.mj_resetData(cls.model, cls.data)
        mujoco.mj_forward(cls.model, cls.data)
        for _ in range(200):
            mujoco.mj_step(cls.model, cls.data)

    def test_25_hz_cycle_in_real_order(self):
        imu = ImuSimulator(self.model)
        imu.reset(self.data)
        frames = []
        for _ in range(400):
            frames.extend(imu.step(self.data, 0.001))
        self.assertEqual(imu.cycles, 10)
        self.assertEqual(imu.frames, 30)
        expected = [
            sensor_udp.IMU_FUNCTION_RAW,
            sensor_udp.IMU_FUNCTION_QUATERNION,
            sensor_udp.IMU_FUNCTION_EULER,
        ] * 10
        self.assertEqual([function for function, _ in frames], expected)

    def test_raw_attitude_and_quaternion_values_at_rest(self):
        imu = ImuSimulator(self.model)
        imu.reset(self.data)
        frames = imu.step(self.data, 0.04)  # one cycle
        self.assertEqual(len(frames), 3)
        (fn_raw, raw_payload), (fn_quat, quat_payload), (fn_euler, euler_payload) = frames
        self.assertEqual(fn_raw, sensor_udp.IMU_FUNCTION_RAW)
        self.assertEqual(fn_quat, sensor_udp.IMU_FUNCTION_QUATERNION)
        self.assertEqual(fn_euler, sensor_udp.IMU_FUNCTION_EULER)

        raw = struct.unpack("<9h", raw_payload)
        accel_g = [sensor_udp.accel_raw_to_g(v) for v in raw[:3]]
        self.assertAlmostEqual(accel_g[2], 1.0, delta=0.01)
        self.assertLess(abs(accel_g[0]), 0.01)
        self.assertLess(abs(accel_g[1]), 0.01)
        self.assertEqual(raw[3:6], (0, 0, 0))  # deadband at rest
        self.assertEqual(raw[6:9], (0, 0, 0))  # 6-axis, no magnetometer

        quat = struct.unpack("<4f", quat_payload)
        norm = math.sqrt(sum(v * v for v in quat))
        self.assertAlmostEqual(norm, 0.9985, delta=0.0002)
        self.assertAlmostEqual(quat[0], 0.9985, delta=0.02)

        euler = struct.unpack("<3f", euler_payload)
        for value in euler:
            self.assertAlmostEqual(value, 0.0, delta=0.05)
        converted = quat_to_euler((quat[0] / norm, quat[1] / norm, quat[2] / norm, quat[3] / norm))
        for got, expected in zip(euler, converted):
            self.assertAlmostEqual(got, expected, places=5)

    def test_yaw_drifts_about_measured_rate(self):
        imu = ImuSimulator(self.model)
        imu.reset(self.data)
        last_euler = None
        for _ in range(1500):  # 60 s at 25 Hz
            frames = imu.step(self.data, 0.04)
            last_euler = struct.unpack("<3f", frames[-1][1])
        roll, pitch, yaw = last_euler
        self.assertAlmostEqual(
            math.degrees(yaw), -0.635, delta=0.06
        )
        self.assertLess(abs(math.degrees(roll)), 1.0)
        self.assertLess(abs(math.degrees(pitch)), 1.0)


class LidarSimulatorTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = mujoco.MjModel.from_xml_path(MODEL_PATH)
        cls.data = mujoco.MjData(cls.model)
        mujoco.mj_resetData(cls.model, cls.data)
        mujoco.mj_forward(cls.model, cls.data)
        for _ in range(200):
            mujoco.mj_step(cls.model, cls.data)

    def _walk(self, simulator, steps=1000, dt=0.001):
        bodies = []
        for _ in range(steps):
            bodies.extend(simulator.step(self.model, self.data, dt))
        return bodies

    def test_data_rate_and_lap_structure(self):
        lidar = LidarSimulator(self.model)
        bodies = self._walk(lidar)
        self.assertEqual(lidar.samples, 4000)
        self.assertEqual(lidar.laps, 6)
        self.assertTrue(105 <= len(bodies) <= 120)

        packets = [
            sensor_udp.parse_lidar_packet(
                sensor_udp.encode_lidar_packet(index, body)
            )
            for index, body in enumerate(bodies)
        ]
        self.assertTrue(all(packet.checksum_ok for packet in packets))
        self.assertEqual([p.sequence for p in packets], list(range(len(packets))))

        start_packets = [p for p in packets if p.ct & 1]
        self.assertEqual(len(start_packets), 6)
        for packet in start_packets:
            self.assertEqual(packet.lsn, 1)
            self.assertEqual(packet.ct, 0x79)

        lap_position = 0
        for packet in packets:
            if packet.ct & 1:
                lap_position = 1
                continue
            if lap_position == 1:
                self.assertEqual(packet.ct, 0x40)
            elif lap_position == 3:
                self.assertEqual(packet.ct, 0x00)
            elif lap_position == 4:
                self.assertEqual(packet.ct, 0x42)
            elif lap_position == 5:
                self.assertEqual(packet.ct, 0x02)
            lap_position += 1

        lsn_values = sorted({p.lsn for p in packets})
        self.assertIn(39, lsn_values)
        self.assertTrue(all(1 <= p.lsn <= 39 for p in packets))
        self.assertTrue(all(len(p.body) <= 10 + 3 * 39 for p in packets))

        points = [sample for packet in packets for sample in packet.samples]
        self.assertTrue(3996 <= len(points) <= 4000)
        for sample in points:
            self.assertGreaterEqual(sample.intensity, 1)
            self.assertLessEqual(sample.intensity, 255)
            self.assertEqual(sample.flag, 0)
            self.assertTrue(0.0 <= sample.angle_deg < 360.0)
            if sample.distance_mm != 0:
                self.assertTrue(50 <= sample.distance_mm <= 12000)
        zero_fraction = sum(1 for s in points if s.distance_mm == 0) / len(points)
        self.assertTrue(0.15 <= zero_fraction <= 0.40)

    def test_dropout_controls_no_return_fraction(self):
        clean = LidarSimulator(self.model, dropout=0.0)
        clean_bodies = self._walk(clean, steps=500)
        clean_points = [
            sample
            for body in clean_bodies
            for sample in sensor_udp.parse_lidar_packet(
                sensor_udp.encode_lidar_packet(0, body)
            ).samples
        ]
        clean_zero = sum(1 for s in clean_points if s.distance_mm == 0) / len(clean_points)
        self.assertLess(clean_zero, 0.1)

        blind = LidarSimulator(self.model, dropout=1.0)
        blind_bodies = self._walk(blind, steps=250)
        blind_points = [
            sample
            for body in blind_bodies
            for sample in sensor_udp.parse_lidar_packet(
                sensor_udp.encode_lidar_packet(0, body)
            ).samples
        ]
        self.assertTrue(blind_points)
        self.assertTrue(all(s.distance_mm == 0 for s in blind_points))

    def test_lidar_uses_real_scene_distances(self):
        lidar = LidarSimulator(self.model, dropout=0.0)
        bodies = self._walk(lidar, steps=250)
        points = [
            sample
            for body in bodies
            for sample in sensor_udp.parse_lidar_packet(
                sensor_udp.encode_lidar_packet(0, body)
            ).samples
        ]
        valid = [s.distance_mm for s in points if s.distance_mm > 0]
        self.assertGreater(len(valid), 800)
        self.assertGreater(max(valid), 1000)
        self.assertLess(min(valid), 1500)
        self.assertTrue(all(50 <= d <= 12000 for d in valid))

    def test_rejects_bad_dropout(self):
        with self.assertRaises(ValueError):
            LidarSimulator(self.model, dropout=-0.1)
        with self.assertRaises(ValueError):
            LidarSimulator(self.model, dropout=1.1)


class EmitSensorEventsTests(unittest.TestCase):
    class FakeSocket:
        def __init__(self):
            self.packets = []

        def sendto(self, packet, address):
            self.packets.append(packet)
            return len(packet)

        def close(self):
            pass

    @classmethod
    def setUpClass(cls):
        cls.model = mujoco.MjModel.from_xml_path(MODEL_PATH)
        cls.data = mujoco.MjData(cls.model)
        mujoco.mj_resetData(cls.model, cls.data)
        mujoco.mj_forward(cls.model, cls.data)
        for _ in range(200):
            mujoco.mj_step(cls.model, cls.data)

    def test_step_sends_due_imu_and_lidar_packets(self):
        fake = self.FakeSocket()
        sender = UdpEventSender("unused", sock=fake)
        sender.address = ("127.0.0.1", 5005)
        imu = ImuSimulator(self.model)
        imu.reset(self.data)
        lidar = LidarSimulator(self.model)
        for _ in range(100):
            emit_sensor_events(sender, imu, lidar, self.model, self.data, 0.001)

        types = [packet[4] for packet in fake.packets]
        self.assertEqual(types.count(sensor_udp.PACK_TYPE_IMU), 6)
        self.assertEqual(types.count(sensor_udp.PACK_TYPE_LIDAR), 11)
        self.assertEqual(sender.imu_sent, 6)
        self.assertEqual(sender.lidar_sent, 11)
        self.assertEqual(sender.sequence, 0)  # no encoder ticks generated

        imu_sequences = [
            sensor_udp.parse_imu_packet(packet).sequence
            for packet in fake.packets
            if packet[4] == sensor_udp.PACK_TYPE_IMU
        ]
        lidar_sequences = [
            sensor_udp.parse_lidar_packet(packet).sequence
            for packet in fake.packets
            if packet[4] == sensor_udp.PACK_TYPE_LIDAR
        ]
        self.assertEqual(imu_sequences, list(range(6)))
        self.assertEqual(lidar_sequences, list(range(11)))

        # Nothing is sent when the sender is disabled.
        sender.close()
        emit_sensor_events(sender, imu, lidar, self.model, self.data, 0.001)
        self.assertEqual(len(fake.packets), 17)


if __name__ == "__main__":
    unittest.main()
