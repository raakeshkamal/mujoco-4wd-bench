import math
import socket
import time
import unittest

from encoder_udp import (
    ODOMETRY_PACKET_SIZE,
    PACK_TYPE_ENCODER_TICK,
    PACK_TYPE_ODOMETRY,
    PACK_TYPE_RESET,
    OdometryReceiver,
    TickEventEmitter,
    UdpEventSender,
    encode_event,
    encode_odometry,
    encode_reset,
    parse_odometry_packet,
    quantize_angle,
)


class ProtocolTests(unittest.TestCase):
    def test_packet_is_sequence_header_type_wheel_direction(self):
        self.assertEqual(
            encode_event(0, 1, 0),
            b"\x00\x00\x00\x00\x01\x00\x01",
        )
        self.assertEqual(
            encode_event(3, -1, 0x01020304),
            b"\x01\x02\x03\x04\x01\x03\xff",
        )

    def test_reset_has_no_wheel_payload(self):
        self.assertEqual(encode_reset(), b"\x00\x00\x00\x00\x02\x00\x00")
        self.assertEqual(len(encode_reset(0xFFFFFFFF)), 7)

    def test_pack_types_are_distinct(self):
        self.assertNotEqual(PACK_TYPE_ENCODER_TICK, PACK_TYPE_RESET)
        self.assertNotIn(
            PACK_TYPE_ODOMETRY,
            (PACK_TYPE_ENCODER_TICK, PACK_TYPE_RESET),
        )

    def test_odometry_packet_roundtrip(self):
        packet = encode_odometry(
            0x01020304, 1.234, -0.5, -math.pi / 2, 99, 7, 2
        )
        self.assertEqual(len(packet), ODOMETRY_PACKET_SIZE)
        self.assertEqual(packet[4], PACK_TYPE_ODOMETRY)
        report = parse_odometry_packet(packet)
        self.assertEqual(report.sequence, 0x01020304)
        self.assertAlmostEqual(report.x_m, 1.234)
        self.assertAlmostEqual(report.y_m, -0.5)
        self.assertAlmostEqual(report.heading_rad, -math.pi / 2)
        self.assertEqual(report.next_sequence, 99)
        self.assertEqual(report.lost_packets, 7)
        self.assertEqual(report.duplicate_packets, 2)

    def test_invalid_odometry_packets_are_rejected(self):
        with self.assertRaises(ValueError):
            parse_odometry_packet(b"\x00" * (ODOMETRY_PACKET_SIZE - 1))
        with self.assertRaises(ValueError):
            parse_odometry_packet(encode_event(0, 1, 0))
        with self.assertRaises(ValueError):
            encode_odometry(-1, 0.0, 0.0, 0.0, 0, 0, 0)
        with self.assertRaises(ValueError):
            encode_odometry(0, math.nan, 0.0, 0.0, 0, 0, 0)

    def test_invalid_packets_are_rejected(self):
        cases = (
            (0, 1, -1),
            (0, 1, 0x100000000),
            (4, 1, 0),
            (-1, 1, 0),
            (0, 0, 0),
            (0, 2, 0),
        )
        for wheel, direction, sequence in cases:
            with self.subTest(wheel=wheel, direction=direction, sequence=sequence):
                with self.assertRaises(ValueError):
                    encode_event(wheel, direction, sequence)
        with self.assertRaises(ValueError):
            encode_event(0, 1, 0, pack_type=256)


class EmitterTests(unittest.TestCase):
    def test_first_sample_is_a_baseline(self):
        emitter = TickEventEmitter(440)
        self.assertEqual(emitter.update([0.0, 0.0, 0.0, 0.0]), [])

    def test_forward_and_reverse_crossings(self):
        emitter = TickEventEmitter(440)
        step = 2 * math.pi / 440
        emitter.reset([0.0, 0.0, 0.0, 0.0])
        events = emitter.update([step * 0.6, 0.0, 0.0, 0.0])
        self.assertEqual([(e.wheel, e.direction) for e in events], [(0, 1)])
        events = emitter.update([step * 0.4, 0.0, 0.0, 0.0])
        self.assertEqual([(e.wheel, e.direction) for e in events], [(0, -1)])

    def test_multiple_ticks_in_one_physics_step(self):
        emitter = TickEventEmitter(440)
        step = 2 * math.pi / 440
        emitter.reset([0.0, 0.0, 0.0, 0.0])
        events = emitter.update([step * 3.2, 0.0, 0.0, 0.0])
        self.assertEqual(len(events), 3)
        self.assertTrue(all(e.direction == 1 for e in events))
        self.assertTrue(all(len(e.packet(9)) == 7 for e in events))

    def test_fractional_rotation_does_not_drift(self):
        emitter = TickEventEmitter(440)
        step = 2 * math.pi / 440
        emitter.reset([0.0, 0.0, 0.0, 0.0])
        count = 0
        for index in range(1, 101):
            events = emitter.update([step * index * 0.1, 0.0, 0.0, 0.0])
            count += len(events)
        self.assertEqual(count, 10)

    def test_all_wheel_ids_are_preserved(self):
        emitter = TickEventEmitter(440)
        step = 2 * math.pi / 440
        emitter.reset([0.0] * 4)
        events = emitter.update([step, step * 2, -step, -step * 2])
        self.assertEqual(
            [(e.wheel, e.direction) for e in events],
            [(0, 1), (1, 1), (1, 1), (2, -1), (3, -1), (3, -1)],
        )

    def test_quantizer_rejects_bad_input(self):
        with self.assertRaises(ValueError):
            quantize_angle(math.nan, 440)
        with self.assertRaises(ValueError):
            quantize_angle(0.0, 0)


class SenderTests(unittest.TestCase):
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

    def test_sender_writes_reset_then_sequential_events(self):
        sender, fake = self.make_sender()
        step = 2 * math.pi / 440
        sender.reset([0.0] * 4)
        self.assertEqual(fake.packets[0][0], encode_reset(0))
        self.assertEqual(sender.sequence, 1)
        self.assertEqual(sender.emit([step * 2.2, 0.0, 0.0, 0.0]), 2)
        packets = [p[0] for p in fake.packets]
        self.assertEqual(packets[1], encode_event(0, 1, 1))
        self.assertEqual(packets[2], encode_event(0, 1, 2))
        self.assertEqual(sender.generated, 2)
        self.assertEqual(sender.sent, 2)
        self.assertEqual(sender.sequence, 3)

    def test_sequence_wraps_at_32_bits(self):
        sender, fake = self.make_sender()
        step = 2 * math.pi / 440
        sender.reset([0.0] * 4)
        sender.sequence = 0xFFFFFFFF
        sender.emit([step, 0.0, 0.0, 0.0])
        self.assertEqual(fake.packets[-1][0], encode_event(0, 1, 0xFFFFFFFF))
        self.assertEqual(sender.sequence, 0)

    def test_real_udp_socket_delivers_seven_bytes(self):
        receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        receiver.bind(("127.0.0.1", 0))
        receiver.settimeout(1.0)
        port = receiver.getsockname()[1]
        sender = UdpEventSender(f"127.0.0.1:{port}")
        step = 2 * math.pi / 440
        sender.reset([0.0] * 4)
        try:
            reset, _ = receiver.recvfrom(16)
            self.assertEqual(reset, encode_reset(0))
            sender.emit([0.0, step, 0.0, 0.0])
            packet, _ = receiver.recvfrom(16)
            self.assertEqual(packet, encode_event(1, 1, 1))
            self.assertEqual(len(packet), 7)
        finally:
            sender.close()
            receiver.close()

    def test_two_way_udp_receives_odometry_from_peer(self):
        fake_esp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        fake_esp.bind(("127.0.0.1", 0))
        fake_esp.settimeout(1.0)
        port = fake_esp.getsockname()[1]
        sender = UdpEventSender(f"127.0.0.1:{port}")
        try:
            sender.reset([0.0] * 4)
            reset, mac_address = fake_esp.recvfrom(64)
            self.assertEqual(reset, encode_reset(0))
            fake_esp.sendto(
                encode_odometry(5, 0.25, -0.10, 0.5, 42, 3, 1),
                mac_address,
            )
            deadline = time.monotonic() + 1.0
            reads = 0
            while reads == 0 and time.monotonic() < deadline:
                reads = sender.poll_odometry()
                if reads == 0:
                    time.sleep(0.01)
            self.assertEqual(reads, 1)
            report = sender.odometry.report
            self.assertIsNotNone(report)
            self.assertEqual(report.sequence, 5)
            self.assertAlmostEqual(report.x_m, 0.25)
            self.assertAlmostEqual(report.y_m, -0.10)
            self.assertAlmostEqual(report.heading_rad, 0.5, delta=1e-5)
            self.assertEqual(report.next_sequence, 42)
            self.assertEqual(report.lost_packets, 3)
            self.assertEqual(report.duplicate_packets, 1)
        finally:
            sender.close()
            fake_esp.close()


class OdometryReceiverTests(unittest.TestCase):
    def test_sequence_gap_duplicate_and_old_packet(self):
        receiver = OdometryReceiver()
        first = encode_odometry(10, 0.1, 0.2, 0.3, 1, 0, 0)
        self.assertTrue(receiver.handle(first))
        self.assertEqual(receiver.received, 1)
        self.assertEqual(receiver.lost, 0)
        self.assertTrue(receiver.handle(encode_odometry(11, 0.2, 0.2, 0.4, 2, 0, 0)))
        self.assertTrue(receiver.handle(encode_odometry(13, 0.3, 0.2, 0.5, 5, 2, 0)))
        self.assertEqual(receiver.lost, 1)
        self.assertAlmostEqual(receiver.report.x_m, 0.3)
        self.assertEqual(receiver.report.lost_packets, 2)

        self.assertFalse(receiver.handle(encode_odometry(13, 0.4, 0.2, 0.6, 5, 2, 0)))
        self.assertEqual(receiver.duplicates, 1)
        self.assertFalse(receiver.handle(encode_odometry(11, 0.5, 0.2, 0.7, 2, 0, 0)))
        self.assertEqual(receiver.out_of_order, 1)
        self.assertFalse(receiver.handle(b"bad"))
        self.assertEqual(receiver.invalid, 1)
        self.assertAlmostEqual(receiver.report.x_m, 0.3)

    def test_board_restart_sequence_is_accepted_as_baseline(self):
        receiver = OdometryReceiver()
        self.assertTrue(receiver.handle(encode_odometry(5000, 0.5, 0.5, 0.5, 0, 0, 0)))
        self.assertTrue(receiver.handle(encode_odometry(5001, 0.6, 0.5, 0.6, 0, 0, 0)))
        self.assertTrue(receiver.handle(encode_odometry(0, 0.0, 0.0, 0.0, 0, 0, 0)))
        self.assertEqual(receiver.restarts, 1)
        self.assertEqual(receiver.out_of_order, 0)
        self.assertEqual(receiver.report.sequence, 0)
        self.assertAlmostEqual(receiver.report.x_m, 0.0)

    def test_clear_report_keeps_link_sequence(self):
        receiver = OdometryReceiver()
        self.assertTrue(receiver.handle(encode_odometry(20, 0.1, 0.0, 0.0, 0, 0, 0)))
        receiver.clear_report()
        self.assertIsNone(receiver.report)
        self.assertTrue(receiver.handle(encode_odometry(21, 0.2, 0.0, 0.0, 0, 0, 0)))
        self.assertEqual(receiver.received, 2)
        self.assertAlmostEqual(receiver.report.x_m, 0.2)


if __name__ == "__main__":
    unittest.main()
