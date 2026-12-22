"""UDP payloads for the simulated T-mini Plus lidar and Yahboom 6-axis IMU.

Both streams share the encoder envelope: a 32-bit big-endian stream sequence,
then a one-byte pack type. Each stream has its own sequence counter, so the
encoder tick sequence (and the ESP32 sequence tracker) is not disturbed.

    byte 0-3   stream sequence, uint32 BE
    byte 4     pack type: 0x04 = IMU, 0x05 = lidar
    byte 5..   sensor payload

IMU packet (type 0x04)
    byte 5 is the real IMU function code, then that serial frame's payload:
        0x04  9 x int16 LE   accel xyz, gyro xyz, magnetometer xyz
        0x16  4 x float32 LE quaternion (w, x, y, z)
        0x26  3 x float32 LE roll, pitch, yaw in radians
    accel_g  = raw * 16 / 32767
    gyro_dps = raw * 2000 / 32767

LIDAR packet (type 0x05)
    bytes 5.. are one real T-mini Plus point packet, untouched:
        PH = AA 55, CT, LSN, FSA (2 LE), LSA (2 LE), CS (2 LE), Si (3 each)
    angle_deg    = (raw >> 1) / 64
    distance_mm  = (dhigh << 6) | (dlow >> 2)   (0 means no return)
    flag         = dlow & 0x03
    sample bytes = intensity, dlow, dhigh
    checksum     = 0x55AA ^ ((LSN << 8) | CT) ^ FSA ^ LSA ^ each sample
"""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass

PACK_TYPE_IMU = 0x04
PACK_TYPE_LIDAR = 0x05

IMU_FUNCTION_RAW = 0x04
IMU_FUNCTION_QUATERNION = 0x16
IMU_FUNCTION_EULER = 0x26

IMU_RAW_PAYLOAD_SIZE = 18
IMU_QUATERNION_PAYLOAD_SIZE = 16
IMU_EULER_PAYLOAD_SIZE = 12

IMU_ACCEL_FULL_SCALE_G = 16.0
IMU_GYRO_FULL_SCALE_DPS = 2000.0

LIDAR_HEADER = b"\xaa\x55"
LIDAR_HEADER_SIZE = 10
LIDAR_DISTANCE_MAX_MM = 16383
LIDAR_FLAG_MAX = 0x03
LIDAR_ANGLE_LSB_DEG = 1.0 / 64.0

SEQUENCE_MASK = 0xFFFFFFFF


def _check_sequence(sequence: int) -> None:
    if not isinstance(sequence, int) or not 0 <= sequence <= SEQUENCE_MASK:
        raise ValueError(f"sequence must fit in 32 bits: {sequence}")


def _check_int16(value: int, name: str) -> None:
    if not isinstance(value, int) or not -32768 <= value <= 32767:
        raise ValueError(f"{name} must fit in signed 16 bits: {value}")


def _check_finite(values, name: str) -> None:
    for value in values:
        if not math.isfinite(value):
            raise ValueError(f"{name} must be finite: {value}")


# --------------------------------------------------------------------------
# IMU packets
# --------------------------------------------------------------------------


def encode_imu_packet(sequence: int, function: int, payload: bytes) -> bytes:
    """Wrap one IMU frame payload: [seq BE32, 0x04, function, payload]."""
    _check_sequence(sequence)
    if function not in (
        IMU_FUNCTION_RAW,
        IMU_FUNCTION_QUATERNION,
        IMU_FUNCTION_EULER,
    ):
        raise ValueError(f"invalid IMU function: {function}")
    expected = {
        IMU_FUNCTION_RAW: IMU_RAW_PAYLOAD_SIZE,
        IMU_FUNCTION_QUATERNION: IMU_QUATERNION_PAYLOAD_SIZE,
        IMU_FUNCTION_EULER: IMU_EULER_PAYLOAD_SIZE,
    }[function]
    payload = bytes(payload)
    if len(payload) != expected:
        raise ValueError(
            f"function 0x{function:02x} needs {expected} payload bytes, got {len(payload)}"
        )
    return struct.pack(">IBB", sequence, PACK_TYPE_IMU, function) + payload


def encode_imu_raw(
    sequence: int,
    accel_raw,
    gyro_raw,
    mag_raw=(0, 0, 0),
) -> bytes:
    """Return a raw 0x04 frame: nine int16 values in the documented scales."""
    accel_raw = tuple(accel_raw)
    gyro_raw = tuple(gyro_raw)
    mag_raw = tuple(mag_raw)
    if (len(accel_raw), len(gyro_raw), len(mag_raw)) != (3, 3, 3):
        raise ValueError("accel, gyro, and magnetometer need three axes each")
    values = accel_raw + gyro_raw + mag_raw
    for name, value in (
        ("accel_x", values[0]),
        ("accel_y", values[1]),
        ("accel_z", values[2]),
        ("gyro_x", values[3]),
        ("gyro_y", values[4]),
        ("gyro_z", values[5]),
        ("mag_x", values[6]),
        ("mag_y", values[7]),
        ("mag_z", values[8]),
    ):
        _check_int16(value, name)
    return encode_imu_packet(
        sequence, IMU_FUNCTION_RAW, struct.pack("<9h", *values)
    )


def encode_imu_quaternion(sequence: int, quaternion_wxyz) -> bytes:
    """Return the 0x16 frame with quaternion order w, x, y, z."""
    quaternion_wxyz = tuple(float(v) for v in quaternion_wxyz)
    if len(quaternion_wxyz) != 4:
        raise ValueError("quaternion needs four values")
    _check_finite(quaternion_wxyz, "quaternion")
    return encode_imu_packet(
        sequence,
        IMU_FUNCTION_QUATERNION,
        struct.pack("<4f", *quaternion_wxyz),
    )


def encode_imu_euler(sequence: int, roll_pitch_yaw) -> bytes:
    """Return the 0x26 frame with roll, pitch, yaw in radians."""
    angles = tuple(float(v) for v in roll_pitch_yaw)
    if len(angles) != 3:
        raise ValueError("euler frame needs three values")
    _check_finite(angles, "euler angles")
    return encode_imu_packet(
        sequence, IMU_FUNCTION_EULER, struct.pack("<3f", *angles)
    )


def accel_raw_to_g(raw: float) -> float:
    return raw * IMU_ACCEL_FULL_SCALE_G / 32767.0


def gyro_raw_to_dps(raw: float) -> float:
    return raw * IMU_GYRO_FULL_SCALE_DPS / 32767.0


def accel_g_to_raw(g: float) -> int:
    value = int(round(g * 32767.0 / IMU_ACCEL_FULL_SCALE_G))
    return max(-32768, min(32767, value))


def gyro_dps_to_raw(dps: float) -> int:
    value = int(round(dps * 32767.0 / IMU_GYRO_FULL_SCALE_DPS))
    return max(-32768, min(32767, value))


@dataclass(frozen=True)
class ImuPacket:
    sequence: int
    function: int
    values: tuple
    payload: bytes


def parse_imu_packet(packet: bytes) -> ImuPacket:
    """Decode one type-0x04 UDP datagram."""
    if len(packet) < 7:
        raise ValueError("IMU packet is too short")
    sequence, pack_type, function = struct.unpack(">IBB", packet[:6])
    if pack_type != PACK_TYPE_IMU:
        raise ValueError(f"unexpected pack type: 0x{pack_type:02x}")
    payload = bytes(packet[6:])
    if function == IMU_FUNCTION_RAW:
        if len(payload) != IMU_RAW_PAYLOAD_SIZE:
            raise ValueError("raw IMU payload must be 18 bytes")
        values = struct.unpack("<9h", payload)
    elif function == IMU_FUNCTION_QUATERNION:
        if len(payload) != IMU_QUATERNION_PAYLOAD_SIZE:
            raise ValueError("quaternion payload must be 16 bytes")
        values = struct.unpack("<4f", payload)
    elif function == IMU_FUNCTION_EULER:
        if len(payload) != IMU_EULER_PAYLOAD_SIZE:
            raise ValueError("euler payload must be 12 bytes")
        values = struct.unpack("<3f", payload)
    else:
        raise ValueError(f"unknown IMU function: 0x{function:02x}")
    return ImuPacket(
        sequence=sequence, function=function, values=values, payload=payload
    )


# --------------------------------------------------------------------------
# Lidar packets
# --------------------------------------------------------------------------


def encode_lidar_angle(angle_deg: float) -> int:
    """Pack an angle into the 16-bit FSA/LSA word: (angle * 64) << 1 | C."""
    if not math.isfinite(angle_deg):
        raise ValueError("angle must be finite")
    quantized = int(round(angle_deg * 64.0)) & 0x7FFF
    return ((quantized << 1) | 1) & 0xFFFF


def decode_lidar_angle(raw: int) -> float:
    """Unpack a 16-bit FSA/LSA word back to degrees."""
    return (raw >> 1) / 64.0


def encode_lidar_distance(distance_mm: int, flag: int = 0) -> tuple[int, int]:
    """Return (dlow, dhigh) for a distance in millimetres and a 2-bit flag."""
    distance = int(distance_mm)
    if not 0 <= distance <= LIDAR_DISTANCE_MAX_MM:
        raise ValueError(f"distance out of range: {distance_mm}")
    if not 0 <= flag <= LIDAR_FLAG_MAX:
        raise ValueError(f"flag out of range: {flag}")
    dlow = ((distance & 0x3F) << 2) | flag
    dhigh = (distance >> 6) & 0xFF
    return dlow, dhigh


def decode_lidar_distance(dlow: int, dhigh: int) -> tuple[int, int]:
    """Return (distance_mm, flag) from the two distance bytes."""
    return (dhigh << 6) | (dlow >> 2), dlow & LIDAR_FLAG_MAX


def lidar_checksum(
    ct: int, lsn: int, fsa_raw: int, lsa_raw: int, sample_bytes: bytes
) -> int:
    """XOR checksum over 16-bit words for the whole point packet."""
    if len(sample_bytes) != 3 * lsn:
        raise ValueError("sample_bytes must hold three bytes per point")
    acc = (
        0x55AA
        ^ (((lsn & 0xFF) << 8) | (ct & 0xFF))
        ^ (fsa_raw & 0xFFFF)
        ^ (lsa_raw & 0xFFFF)
    )
    for index in range(lsn):
        b0 = sample_bytes[3 * index]
        b1 = sample_bytes[3 * index + 1]
        b2 = sample_bytes[3 * index + 2]
        acc ^= b0 ^ ((b2 << 8) | b1)
    return acc & 0xFFFF


def encode_lidar_body(ct: int, fsa_deg: float, lsa_deg: float, samples) -> bytes:
    """Return one T-mini Plus point packet body, starting with AA 55.

    samples is an iterable of (distance_mm, intensity, flag). At least one
    sample is required; the lap-start packet uses a single sample.
    """
    samples = list(samples)
    lsn = len(samples)
    if not 1 <= lsn <= 255:
        raise ValueError(f"packet needs 1-255 samples, got {lsn}")
    if not 0 <= ct <= 0xFF:
        raise ValueError(f"CT must fit in one byte: {ct}")
    fsa_raw = encode_lidar_angle(fsa_deg)
    lsa_raw = encode_lidar_angle(lsa_deg)
    sample_bytes = bytearray()
    for distance_mm, intensity, flag in samples:
        intensity = int(intensity)
        if not 0 <= intensity <= 255:
            raise ValueError(f"intensity must fit in one byte: {intensity}")
        dlow, dhigh = encode_lidar_distance(distance_mm, flag)
        sample_bytes += bytes((intensity, dlow, dhigh))
    checksum = lidar_checksum(ct, lsn, fsa_raw, lsa_raw, bytes(sample_bytes))
    return (
        LIDAR_HEADER
        + bytes((ct, lsn))
        + struct.pack("<HHH", fsa_raw, lsa_raw, checksum)
        + bytes(sample_bytes)
    )


def encode_lidar_packet(sequence: int, body: bytes) -> bytes:
    """Wrap one point packet body: [seq BE32, 0x05, AA 55 ...]."""
    _check_sequence(sequence)
    body = bytes(body)
    if len(body) < LIDAR_HEADER_SIZE + 3 or body[:2] != LIDAR_HEADER:
        raise ValueError("lidar body must start with AA 55 and hold one sample")
    lsn = body[3]
    if len(body) != LIDAR_HEADER_SIZE + 3 * lsn:
        raise ValueError("lidar body length does not match LSN")
    return struct.pack(">IB", sequence, PACK_TYPE_LIDAR) + body


@dataclass(frozen=True)
class LidarSample:
    angle_deg: float
    distance_mm: int
    intensity: int
    flag: int


@dataclass(frozen=True)
class LidarPacket:
    sequence: int
    ct: int
    lsn: int
    fsa_raw: int
    lsa_raw: int
    checksum: int
    checksum_ok: bool
    samples: tuple[LidarSample, ...]
    body: bytes


def parse_lidar_packet(packet: bytes) -> LidarPacket:
    """Decode one type-0x05 UDP datagram."""
    if len(packet) < 5 + LIDAR_HEADER_SIZE + 3:
        raise ValueError("lidar packet is too short")
    sequence, pack_type = struct.unpack(">IB", packet[:5])
    if pack_type != PACK_TYPE_LIDAR:
        raise ValueError(f"unexpected pack type: 0x{pack_type:02x}")
    body = bytes(packet[5:])
    if body[:2] != LIDAR_HEADER:
        raise ValueError("missing lidar header AA 55")
    ct = body[2]
    lsn = body[3]
    if lsn == 0:
        raise ValueError("lidar packet has zero samples")
    if len(body) != LIDAR_HEADER_SIZE + 3 * lsn:
        raise ValueError("lidar body length does not match LSN")
    fsa_raw, lsa_raw, checksum = struct.unpack("<HHH", body[4:10])
    sample_bytes = body[10:]
    expected = lidar_checksum(ct, lsn, fsa_raw, lsa_raw, sample_bytes)
    angle0 = decode_lidar_angle(fsa_raw)
    angle1 = decode_lidar_angle(lsa_raw)
    span = (angle1 - angle0) % 360.0 if lsn > 1 else 0.0
    samples = []
    for index in range(lsn):
        intensity = sample_bytes[3 * index]
        dlow = sample_bytes[3 * index + 1]
        dhigh = sample_bytes[3 * index + 2]
        distance_mm, flag = decode_lidar_distance(dlow, dhigh)
        angle_deg = (
            angle0 + span * index / (lsn - 1) if lsn > 1 else angle0
        ) % 360.0
        samples.append(
            LidarSample(
                angle_deg=angle_deg,
                distance_mm=distance_mm,
                intensity=intensity,
                flag=flag,
            )
        )
    return LidarPacket(
        sequence=sequence,
        ct=ct,
        lsn=lsn,
        fsa_raw=fsa_raw,
        lsa_raw=lsa_raw,
        checksum=checksum,
        checksum_ok=expected == checksum,
        samples=tuple(samples),
        body=body,
    )
