"""C30D STM32 serial protocol: 11-byte command encoder and 24-byte streaming feedback parser."""

from __future__ import annotations

from dataclasses import dataclass
import math

# Ref: docs/REFERENCE.md#HW-C30D (C30D serial frame format & scaling)
FRAME_HEADER = 0x7B
FRAME_TAIL = 0x7D
CMD_FRAME_SIZE = 11
FEEDBACK_FRAME_SIZE = 24
# Ref: docs/REFERENCE.md#HW-USB (C30D 115200 8N1 on middle USB-C port, fixed by-id 0002)
BAUD_RATE = 115200
DEFAULT_SERIAL_PORT = '/dev/serial/by-id/usb-WCH.CN_USB_Single_Serial_0002-if00'

# Ref: docs/REFERENCE.md#HW-C30D (m/s -> mm/s, rad/s -> mrad/s, raw accel/gyro/voltage divisors)
SPEED_SCALE = 1000.0
ACCEL_SCALE = 1672.0
GYRO_SCALE = 3753.0
VOLTAGE_SCALE = 1000.0


@dataclass(frozen=True, slots=True)
class Feedback:
    """Decoded 24-byte C30D STM32 feedback frame in SI units."""

    stop_flag: int
    vx: float
    vy: float
    wz: float
    accel_x: float
    accel_y: float
    accel_z: float
    gyro_x: float
    gyro_y: float
    gyro_z: float
    voltage: float


class FrameError(ValueError):
    """Raised when a byte sequence is not a valid 24-byte feedback frame."""


def bcc(data: bytes | bytearray) -> int:
    """Compute XOR block check character across all bytes."""
    out = 0
    for byte in data:
        out ^= byte
    return out


def _int16_wire(value: float, scale: float, name: str) -> bytes:
    if not math.isfinite(value):
        raise ValueError(f'{name} is not finite: {value!r}')
    raw = int(value * scale)  # C-style truncation toward zero
    if not -32768 <= raw <= 32767:
        raise ValueError(f'{name}={value} exceeds int16 range after x{scale:g}')
    return raw.to_bytes(2, 'big', signed=True)


def encode_command(vx: float, wz: float) -> bytes:
    """Encode a 11-byte C30D Ackermann command frame (bytes 1-2 strictly 0x00, vy=0)."""
    vx_bytes = _int16_wire(vx, SPEED_SCALE, 'vx')
    vy_bytes = b'\x00\x00'
    wz_bytes = _int16_wire(wz, SPEED_SCALE, 'wz')
    body = bytes([FRAME_HEADER, 0x00, 0x00]) + vx_bytes + vy_bytes + wz_bytes
    return body + bytes([bcc(body), FRAME_TAIL])


def stop_command() -> bytes:
    """Encode an all-zero 11-byte C30D stop command frame."""
    return encode_command(0.0, 0.0)


def _i16(frame: bytes, offset: int) -> int:
    return int.from_bytes(frame[offset:offset + 2], 'big', signed=True)


def check_feedback_frame(frame: bytes) -> None:
    """Validate length, header, tail, and XOR BCC of a 24-byte feedback frame."""
    if len(frame) != FEEDBACK_FRAME_SIZE:
        raise FrameError(f'length {len(frame)} != {FEEDBACK_FRAME_SIZE}')
    if frame[0] != FRAME_HEADER:
        raise FrameError(f'header 0x{frame[0]:02X} != 0x{FRAME_HEADER:02X}')
    if frame[-1] != FRAME_TAIL:
        raise FrameError(f'tail 0x{frame[-1]:02X} != 0x{FRAME_TAIL:02X}')
    expected = bcc(frame[:22])
    if frame[22] != expected:
        raise FrameError(f'BCC 0x{frame[22]:02X} != 0x{expected:02X}')


def decode_feedback(frame: bytes | bytearray) -> Feedback:
    """Decode one validated 24-byte STM32 feedback frame into SI units."""
    raw = bytes(frame)
    check_feedback_frame(raw)
    return Feedback(
        stop_flag=raw[1],
        vx=_i16(raw, 2) / SPEED_SCALE,
        vy=_i16(raw, 4) / SPEED_SCALE,
        wz=_i16(raw, 6) / SPEED_SCALE,
        accel_x=_i16(raw, 8) / ACCEL_SCALE,
        accel_y=_i16(raw, 10) / ACCEL_SCALE,
        accel_z=_i16(raw, 12) / ACCEL_SCALE,
        gyro_x=_i16(raw, 14) / GYRO_SCALE,
        gyro_y=_i16(raw, 16) / GYRO_SCALE,
        gyro_z=_i16(raw, 18) / GYRO_SCALE,
        voltage=int.from_bytes(raw[20:22], 'big') / VOLTAGE_SCALE,
    )


class FeedbackStream:
    """Streaming 24-byte C30D feedback parser handling sticky/split frames and bad checksums."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.dropped_bytes = 0
        self.bad_frames = 0

    def feed(self, chunk: bytes | bytearray) -> list[Feedback]:
        """Append incoming bytes and return all complete, valid Feedback frames."""
        self._buf.extend(chunk)
        frames: list[Feedback] = []
        while True:
            start = self._buf.find(FRAME_HEADER)
            if start < 0:
                self.dropped_bytes += len(self._buf)
                self._buf.clear()
                return frames
            if start > 0:
                self.dropped_bytes += start
                del self._buf[:start]
            if len(self._buf) < FEEDBACK_FRAME_SIZE:
                return frames
            candidate = bytes(self._buf[:FEEDBACK_FRAME_SIZE])
            try:
                frames.append(decode_feedback(candidate))
            except FrameError:
                self.bad_frames += 1
                self.dropped_bytes += 1
                del self._buf[:1]
                continue
            del self._buf[:FEEDBACK_FRAME_SIZE]
