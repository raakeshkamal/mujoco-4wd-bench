"""Seven-byte encoder-tick events for the MuJoCo bench.

Each datagram starts with a global 32-bit sequence number and a pack type,
followed by one wheel ID and one signed direction. The emitter quantizes the absolute MuJoCo hinge
angle, so fractional rotation is retained between physics steps instead of
being rounded away on every packet.
"""

from __future__ import annotations

import math
import socket
import struct
from dataclasses import dataclass

from sensor_udp import encode_imu_packet, encode_lidar_packet

WHEEL_NAMES = ("FL", "FR", "RL", "RR")
DEFAULT_COUNTS_PER_REV = 440.0
DEFAULT_UDP_PORT = 5005
PACK_TYPE_ENCODER_TICK = 0x01
PACK_TYPE_RESET = 0x02
PACK_TYPE_ODOMETRY = 0x03
PACKET_SIZE = 7
ODOMETRY_PACKET_SIZE = 29
SEQUENCE_MASK = 0xFFFFFFFF


def parse_udp_target(text: str) -> tuple[str, int]:
    """Parse HOST or HOST:PORT, using port 5005 when omitted."""
    host, separator, port = text.rpartition(":")
    if not separator:
        return text, DEFAULT_UDP_PORT
    if not host:
        raise ValueError("UDP host cannot be empty")
    return host, int(port)


def encode_event(
    wheel: int,
    direction: int,
    sequence: int,
    pack_type: int = PACK_TYPE_ENCODER_TICK,
) -> bytes:
    """Return [sequence BE32, type, wheel, direction] as seven bytes."""
    if not 0 <= pack_type <= 0xFF:
        raise ValueError(f"invalid pack type: {pack_type}")
    if not 0 <= sequence <= SEQUENCE_MASK:
        raise ValueError(f"sequence must fit in 32 bits: {sequence}")
    if not 0 <= wheel < len(WHEEL_NAMES):
        raise ValueError(f"invalid wheel ID: {wheel}")
    if direction not in (-1, 1):
        raise ValueError(f"direction must be +1 or -1: {direction}")
    return bytes(
        (
            (sequence >> 24) & 0xFF,
            (sequence >> 16) & 0xFF,
            (sequence >> 8) & 0xFF,
            sequence & 0xFF,
            pack_type,
            wheel,
            direction & 0xFF,
        )
    )


def encode_reset(sequence: int = 0) -> bytes:
    """Return a reset packet with no wheel event payload."""
    if not 0 <= sequence <= SEQUENCE_MASK:
        raise ValueError(f"sequence must fit in 32 bits: {sequence}")
    return bytes(
        (
            (sequence >> 24) & 0xFF,
            (sequence >> 16) & 0xFF,
            (sequence >> 8) & 0xFF,
            sequence & 0xFF,
            PACK_TYPE_RESET,
            0,
            0,
        )
    )


def quantize_angle(angle: float, counts_per_rev: float) -> int:
    """Convert an absolute angle to a stable integer tick position.

    The half-tick offset gives every boundary one consistent owner.  Unlike
    rounding a delta on each step, this cannot accumulate rounding drift.
    """
    if not math.isfinite(angle):
        raise ValueError("wheel angle must be finite")
    if not math.isfinite(counts_per_rev) or counts_per_rev <= 0:
        raise ValueError("counts_per_rev must be positive")
    return math.floor(angle * counts_per_rev / (2.0 * math.pi) + 0.5)


@dataclass(frozen=True)
class OdometryReport:
    sequence: int
    x_m: float
    y_m: float
    heading_rad: float
    next_sequence: int
    lost_packets: int
    duplicate_packets: int


def encode_odometry(
    sequence: int,
    x_m: float,
    y_m: float,
    heading_rad: float,
    next_sequence: int,
    lost_packets: int,
    duplicate_packets: int,
) -> bytes:
    """Return the 29-byte ESP32 odometry report packet."""
    for name, value in (
        ("sequence", sequence),
        ("next_sequence", next_sequence),
        ("lost_packets", lost_packets),
        ("duplicate_packets", duplicate_packets),
    ):
        if not 0 <= value <= SEQUENCE_MASK:
            raise ValueError(f"{name} must fit in 32 bits: {value}")
    if not all(math.isfinite(value) for value in (x_m, y_m, heading_rad)):
        raise ValueError("odometry values must be finite")
    x_mm = int(round(x_m * 1000.0))
    y_mm = int(round(y_m * 1000.0))
    heading_mdeg = int(round(math.degrees(heading_rad) * 1000.0))
    for name, value in (
        ("x_mm", x_mm),
        ("y_mm", y_mm),
        ("heading_mdeg", heading_mdeg),
    ):
        if not -(1 << 31) <= value < (1 << 31):
            raise ValueError(f"{name} must fit in signed 32 bits: {value}")
    return struct.pack(
        ">IBiiiIII",
        sequence,
        PACK_TYPE_ODOMETRY,
        x_mm,
        y_mm,
        heading_mdeg,
        next_sequence,
        lost_packets,
        duplicate_packets,
    )


def parse_odometry_packet(packet: bytes) -> OdometryReport:
    """Decode a 29-byte type-0x03 odometry report from the ESP32."""
    if len(packet) != ODOMETRY_PACKET_SIZE:
        raise ValueError(f"odometry packet must be {ODOMETRY_PACKET_SIZE} bytes")
    (
        sequence,
        pack_type,
        x_mm,
        y_mm,
        heading_mdeg,
        next_sequence,
        lost_packets,
        duplicate_packets,
    ) = struct.unpack(">IBiiiIII", packet)
    if pack_type != PACK_TYPE_ODOMETRY:
        raise ValueError(f"unexpected pack type: {pack_type}")
    return OdometryReport(
        sequence=sequence,
        x_m=x_mm / 1000.0,
        y_m=y_mm / 1000.0,
        heading_rad=math.radians(heading_mdeg / 1000.0),
        next_sequence=next_sequence,
        lost_packets=lost_packets,
        duplicate_packets=duplicate_packets,
    )


class OdometryReceiver:
    """Track ESP32 odometry reports and reject old or duplicate packets."""

    def __init__(self):
        self.link_valid = False
        self.last_sequence = None
        self.expected_sequence = None
        self.report = None
        self.received = 0
        self.lost = 0
        self.duplicates = 0
        self.out_of_order = 0
        self.restarts = 0
        self.invalid = 0

    def clear_report(self) -> None:
        """Forget the displayed pose while keeping link sequence tracking."""
        self.report = None

    def handle(self, packet: bytes) -> bool:
        try:
            report = parse_odometry_packet(packet)
        except ValueError:
            self.invalid += 1
            return False

        if not self.link_valid:
            self.link_valid = True
            self.last_sequence = report.sequence
            self.expected_sequence = (report.sequence + 1) & SEQUENCE_MASK
            self.report = report
            self.received = 1
            return True

        difference = (report.sequence - self.expected_sequence) & SEQUENCE_MASK
        if difference == 0:
            self.last_sequence = report.sequence
            self.expected_sequence = (report.sequence + 1) & SEQUENCE_MASK
            self.received += 1
            self.report = report
            return True

        if difference < 0x80000000:
            self.lost += difference
            self.last_sequence = report.sequence
            self.expected_sequence = (report.sequence + 1) & SEQUENCE_MASK
            self.received += 1
            self.report = report
            return True

        backward = (self.expected_sequence - report.sequence) & SEQUENCE_MASK
        if backward > 100:
            # A rebooted board restarts its odometry sequence. Accept it as
            # a fresh baseline instead of rejecting every report as old.
            self.restarts += 1
            self.last_sequence = report.sequence
            self.expected_sequence = (report.sequence + 1) & SEQUENCE_MASK
            self.received += 1
            self.report = report
            return True

        if report.sequence == self.last_sequence:
            self.duplicates += 1
        else:
            self.out_of_order += 1
        return False


@dataclass(frozen=True)
class TickEvent:
    wheel: int
    direction: int

    def packet(self, sequence: int) -> bytes:
        return encode_event(self.wheel, self.direction, sequence)


class TickEventEmitter:
    """Turn absolute wheel angles into individual signed tick events."""

    def __init__(self, counts_per_rev: float = DEFAULT_COUNTS_PER_REV):
        if not math.isfinite(counts_per_rev) or counts_per_rev <= 0:
            raise ValueError("counts_per_rev must be positive")
        self.counts_per_rev = float(counts_per_rev)
        self._previous: list[int] | None = None

    def reset(self, angles: list[float] | tuple[float, ...]) -> None:
        """Set the baseline without emitting events for the initial position."""
        self._previous = [quantize_angle(a, self.counts_per_rev) for a in angles]
        if len(self._previous) != len(WHEEL_NAMES):
            raise ValueError("exactly four wheel angles are required")

    def update(self, angles: list[float] | tuple[float, ...]) -> list[TickEvent]:
        """Return every tick boundary crossed since the previous update."""
        if len(angles) != len(WHEEL_NAMES):
            raise ValueError("exactly four wheel angles are required")
        current = [quantize_angle(a, self.counts_per_rev) for a in angles]
        if self._previous is None:
            self._previous = current
            return []

        events: list[TickEvent] = []
        for wheel, (before, after) in enumerate(zip(self._previous, current)):
            difference = after - before
            direction = 1 if difference > 0 else -1
            for _ in range(abs(difference)):
                events.append(TickEvent(wheel, direction))
        self._previous = current
        return events


class UdpEventSender:
    """Send one nonblocking UDP datagram for each emitter event."""

    def __init__(
        self,
        target: str,
        counts_per_rev: float = DEFAULT_COUNTS_PER_REV,
        sock: socket.socket | None = None,
    ):
        self.emitter = TickEventEmitter(counts_per_rev)
        self.odometry = OdometryReceiver()
        self.sequence = 0
        self.generated = 0
        self.sent = 0
        self.errors = 0
        self.imu_sequence = 0
        self.lidar_sequence = 0
        self.imu_sent = 0
        self.lidar_sent = 0
        self.imu_errors = 0
        self.lidar_errors = 0
        self._reported_errors = 0
        self._reported_sensor_errors = 0
        if sock is not None:
            self.sock = sock
            self.address = None
            self.odometry = OdometryReceiver()
            return

        host, port = parse_udp_target(target)
        try:
            info = socket.getaddrinfo(host, port, socket.AF_INET, socket.SOCK_DGRAM)[0]
            self.address = info[4]
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.bind(("", 0))
            self.sock.setblocking(False)
        except OSError as error:
            self.sock = None
            self.address = None
            raise OSError(f"cannot resolve UDP target {host}:{port}: {error}") from error
        print(
            f"[udp] tick events, IMU frames, lidar packets -> "
            f"{self.address[0]}:{self.address[1]}",
            flush=True,
        )

    @property
    def enabled(self) -> bool:
        return self.sock is not None and self.address is not None

    def reset(self, angles: list[float] | tuple[float, ...]) -> None:
        self.emitter.reset(angles)
        self.odometry.clear_report()
        self.sequence = 0
        self.generated = 0
        self.sent = 0
        self.errors = 0
        self.imu_sequence = 0
        self.lidar_sequence = 0
        self.imu_sent = 0
        self.lidar_sent = 0
        self.imu_errors = 0
        self.lidar_errors = 0
        self._reported_errors = 0
        self._reported_sensor_errors = 0
        if self.enabled:
            try:
                self.sock.sendto(encode_reset(0), self.address)
            except OSError as error:
                self.errors += 1
                print(f"[udp] reset send failed: {error}", flush=True)
        # Reset occupies sequence zero; the first tick is sequence one.
        self.sequence = 1

    def poll_odometry(self, max_reads: int = 256) -> int:
        """Read pending ESP32 odometry reports from the shared socket."""
        if self.sock is None:
            return 0
        count = 0
        for _ in range(max_reads):
            try:
                packet, _source = self.sock.recvfrom(128)
            except OSError:
                break
            self.odometry.handle(packet)
            count += 1
        return count

    def emit(self, angles: list[float] | tuple[float, ...]) -> int:
        """Emit all newly crossed ticks and return the datagram count."""
        events = self.emitter.update(angles)
        if not self.enabled:
            return 0
        for event in events:
            sequence = self.sequence
            self.sequence = (self.sequence + 1) & SEQUENCE_MASK
            self.generated += 1
            try:
                self.sock.sendto(event.packet(sequence), self.address)
                self.sent += 1
            except OSError as error:
                self.errors += 1
                if self._reported_errors < 5:
                    print(f"[udp] send failed: {error}", flush=True)
                    self._reported_errors += 1
        return len(events)

    def _send_sensor(self, packet: bytes, stream: str) -> bool:
        try:
            self.sock.sendto(packet, self.address)
            return True
        except OSError as error:
            if stream == "imu":
                self.imu_errors += 1
            else:
                self.lidar_errors += 1
            if self._reported_sensor_errors < 5:
                print(f"[udp] {stream} send failed: {error}", flush=True)
                self._reported_sensor_errors += 1
            return False

    def emit_imu(self, function: int, payload: bytes) -> bool:
        """Send one simulated IMU frame (type 0x04, own sequence)."""
        if not self.enabled:
            return False
        packet = encode_imu_packet(self.imu_sequence, function, payload)
        self.imu_sequence = (self.imu_sequence + 1) & SEQUENCE_MASK
        if self._send_sensor(packet, "imu"):
            self.imu_sent += 1
            return True
        return False

    def emit_lidar(self, body: bytes) -> bool:
        """Send one simulated lidar point packet (type 0x05, own sequence)."""
        if not self.enabled:
            return False
        packet = encode_lidar_packet(self.lidar_sequence, body)
        self.lidar_sequence = (self.lidar_sequence + 1) & SEQUENCE_MASK
        if self._send_sensor(packet, "lidar"):
            self.lidar_sent += 1
            return True
        return False

    def close(self) -> None:
        if self.sock is not None:
            self.sock.close()
            self.sock = None
