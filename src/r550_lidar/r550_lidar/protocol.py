"""LSLIDAR N10P read-only serial protocol, scan assembly, masking, and footprint self-check."""

from __future__ import annotations

from collections import namedtuple
from collections.abc import Sequence
from dataclasses import dataclass
import math

# Ref: docs/REFERENCE.md#HW-N10P (N10P 108-byte dual-echo serial packet format)
HEADER = b'\xa5\x5a'
PACKET_SIZE = 108
POINTS_PER_PACKET = 16
POINT_STRIDE = 6
DATA_START = 7
START_ANGLE_AT = 5
END_ANGLE_AT = 105
NO_RETURN = 0xFFFF
# Ref: docs/REFERENCE.md#HW-USB (N10P 460800 8N1 read-only serial baud)
BAUD_RATE = 460800

# Ref: docs/REFERENCE.md#HW-N10P (480 bins = 0.75 deg/bin; range_min 0.1 m, range_max 25.0 m)
DEFAULT_BINS = 480
DEFAULT_RANGE_MIN_M = 0.1
DEFAULT_RANGE_MAX_M = 25.0
# Ref: docs/PHYSICAL_DEFECTS.md#PHY-05 (N10P constant +3.6 cm range bias)
DEFAULT_RANGE_OFFSET_M = 0.036
# Ref: docs/PHYSICAL_DEFECTS.md#PHY-02 (rear C30D stanchion & USB cable blind sectors)
DEFAULT_MASK_SECTORS_DEG = '168:181,184:222'
# Ref: docs/REFERENCE.md#HW-GEOM (laser_link extrinsics & chassis footprint bounds)
DEFAULT_LASER_X_M = 0.13
DEFAULT_LASER_Y_M = 0.0
DEFAULT_FOOTPRINT_X_MIN_M = -0.031
DEFAULT_FOOTPRINT_X_MAX_M = 0.240
DEFAULT_FOOTPRINT_Y_MAX_M = 0.095

Packet = namedtuple('Packet', 'start_deg end_deg points echo2', defaults=((),))


class PacketError(ValueError):
    """Bytes do not form a valid N10P 108-byte dual-echo packet."""


def checksum(data: bytes) -> int:
    """Return low 8 bits of byte sum."""
    return sum(data) & 0xFF


def _u16(data: bytes, idx: int) -> int:
    return (data[idx] << 8) | data[idx + 1]


def decode_packet(packet: bytes | bytearray | memoryview) -> Packet:
    """Decode one 108-byte N10P dual-echo frame; raise PacketError if invalid."""
    raw = bytes(packet)
    if len(raw) != PACKET_SIZE:
        raise PacketError(f'length {len(raw)} != {PACKET_SIZE}')
    if raw[:2] != HEADER:
        raise PacketError('header is not A5 5A')
    expected = checksum(raw[:-1])
    if raw[-1] != expected:
        raise PacketError(f'checksum 0x{raw[-1]:02X} != 0x{expected:02X}')
    start_deg = _u16(raw, START_ANGLE_AT) / 100.0
    end_deg = _u16(raw, END_ANGLE_AT) / 100.0
    if start_deg > 360.0 or end_deg > 360.0:
        raise PacketError(f'angle out of range: start={start_deg}, end={end_deg}')
    span = end_deg - start_deg if end_deg >= start_deg else end_deg + 360.0 - start_deg
    step = span / (POINTS_PER_PACKET - 1)
    points: list[tuple[float, float, int]] = []
    echo2: list[tuple[float, float, int]] = []
    for slot in range(POINTS_PER_PACKET):
        offset = DATA_START + slot * POINT_STRIDE
        deg = (start_deg + step * slot) % 360.0
        dist1 = _u16(raw, offset)
        if dist1 not in (NO_RETURN, 0):
            points.append((deg, dist1 / 1000.0, raw[offset + 2]))
        dist2 = _u16(raw, offset + 3)
        if dist2 not in (NO_RETURN, 0):
            echo2.append((deg, dist2 / 1000.0, raw[offset + 5]))
    return Packet(start_deg, end_deg, points, echo2)


def encode_packet(
    start_deg: float,
    end_deg: float,
    distances_mm: list[int | None],
    intensity: int = 100,
    echo2_mm: list[int | None] | None = None,
    intensity2: int = 0,
) -> bytes:
    """Build one 108-byte N10P dual-echo frame (None encodes 0xFFFF no-return)."""
    if len(distances_mm) != POINTS_PER_PACKET:
        raise ValueError(f'expected {POINTS_PER_PACKET} distances, got {len(distances_mm)}')
    body = bytearray(PACKET_SIZE - 1)
    body[0:2] = HEADER
    body[2] = PACKET_SIZE
    body[3] = POINTS_PER_PACKET
    body[START_ANGLE_AT:START_ANGLE_AT + 2] = int(round(start_deg * 100)).to_bytes(2, 'big')
    body[END_ANGLE_AT:END_ANGLE_AT + 2] = int(round(end_deg * 100)).to_bytes(2, 'big')
    second = distances_mm if echo2_mm is None else echo2_mm
    if len(second) != POINTS_PER_PACKET:
        raise ValueError(f'expected {POINTS_PER_PACKET} echo2 distances, got {len(second)}')
    for slot, dist1 in enumerate(distances_mm):
        offset = DATA_START + slot * POINT_STRIDE
        raw1 = NO_RETURN if dist1 is None else int(dist1)
        body[offset:offset + 2] = raw1.to_bytes(2, 'big')
        body[offset + 2] = 0 if dist1 is None else int(intensity)
        dist2 = second[slot]
        raw2 = NO_RETURN if dist2 is None else int(dist2)
        body[offset + 3:offset + 5] = raw2.to_bytes(2, 'big')
        body[offset + 5] = 0 if dist2 is None else int(intensity2)
    return bytes(body) + bytes([checksum(body)])


class PacketStream:
    """Reassemble validated N10P packets from a raw serial byte stream."""

    def __init__(self) -> None:
        self.buf = bytearray()
        self.bad_packets = 0
        self.dropped_bytes = 0

    def feed(self, chunk: bytes | bytearray) -> list[Packet]:
        """Append bytes and return all complete decoded packets."""
        self.buf.extend(chunk)
        out: list[Packet] = []
        while True:
            start = self.buf.find(HEADER)
            if start < 0:
                keep = 1 if self.buf[-1:] == HEADER[:1] else 0
                self.dropped_bytes += len(self.buf) - keep
                del self.buf[:len(self.buf) - keep]
                return out
            if start > 0:
                self.dropped_bytes += start
                del self.buf[:start]
            if len(self.buf) < PACKET_SIZE:
                return out
            try:
                out.append(decode_packet(self.buf[:PACKET_SIZE]))
            except PacketError:
                self.bad_packets += 1
                self.dropped_bytes += 1
                del self.buf[:1]
                continue
            del self.buf[:PACKET_SIZE]


def lidar_deg_to_ros_rad(deg: float, offset_deg: float = 0.0) -> float:
    """Convert clockwise lidar degrees to counter-clockwise ROS radians in [0, 2*pi)."""
    return math.radians((360.0 - deg + offset_deg) % 360.0)


class ScanAssembler:
    """Collect N10P packets across one revolution and bin into fixed-size LaserScan arrays."""

    def __init__(
        self,
        bins: int = DEFAULT_BINS,
        range_min: float = DEFAULT_RANGE_MIN_M,
        range_max: float = DEFAULT_RANGE_MAX_M,
        offset_deg: float = 0.0,
        range_offset: float = DEFAULT_RANGE_OFFSET_M,
    ) -> None:
        self.bins = int(bins)
        self.range_min = float(range_min)
        self.range_max = float(range_max)
        self.offset_deg = float(offset_deg)
        self.range_offset = float(range_offset)
        self.points: list[tuple[float, float, int]] = []
        self.points2: list[tuple[float, float, int]] = []
        self.last_start: float | None = None
        self.revolutions = 0
        self.intensities: list[float] | None = None
        self.ranges2: list[float] | None = None
        self.intensities2: list[float] | None = None

    def add(self, packet: Packet) -> list[float] | None:
        """Accumulate one packet; return binned ranges when a complete revolution wraps."""
        done: list[float] | None = None
        if self.last_start is not None and packet.start_deg < self.last_start:
            if self.revolutions > 0:
                done = self._bin()
            self.revolutions += 1
            self.points = []
            self.points2 = []
        self.last_start = packet.start_deg
        self.points.extend(packet.points)
        self.points2.extend(packet.echo2)
        return done

    def _bin(self) -> list[float]:
        ranges, self.intensities = self._bin_points(self.points)
        self.ranges2, self.intensities2 = self._bin_points(self.points2)
        return ranges

    def _bin_points(
        self, points: list[tuple[float, float, int]]
    ) -> tuple[list[float], list[float]]:
        ranges = [math.inf] * self.bins
        intensities = [0.0] * self.bins
        width = 2.0 * math.pi / self.bins
        for deg, rng, inten in points:
            rng -= self.range_offset
            if not (self.range_min <= rng <= self.range_max):
                continue
            k = int(round(lidar_deg_to_ros_rad(deg, self.offset_deg) / width)) % self.bins
            if rng < ranges[k]:
                ranges[k] = rng
                intensities[k] = float(inten)
        return ranges, intensities


def parse_sectors(text: str) -> list[tuple[float, float]]:
    """Parse 'start:end,start:end' in ROS degrees (0 = front, CCW); supports 360 wrap."""
    sectors: list[tuple[float, float]] = []
    for part in text.replace(' ', '').split(','):
        if not part:
            continue
        pieces = part.split(':')
        if len(pieces) != 2 or not pieces[0] or not pieces[1]:
            raise ValueError(f'invalid sector specification: {part!r}')
        sectors.append((float(pieces[0]) % 360.0, float(pieces[1]) % 360.0))
    return sectors


def mask_ranges(ranges: list[float], sectors: list[tuple[float, float]]) -> list[float]:
    """Return a copy of ranges with beams inside any masked sector set to math.inf."""
    if not sectors:
        return list(ranges)
    n = len(ranges)
    out = list(ranges)
    for k in range(n):
        deg = k * 360.0 / n
        for start_deg, end_deg in sectors:
            inside = (
                start_deg <= deg <= end_deg
                if start_deg <= end_deg
                else (deg >= start_deg or deg <= end_deg)
            )
            if inside:
                out[k] = math.inf
                break
    return out


@dataclass(frozen=True)
class InteriorObstruction:
    """Summary of unmasked lidar beams falling inside the chassis footprint."""

    count: int
    min_range_m: float
    nearest_angle_deg: float
    nearest_base_xy: tuple[float, float]

    def format_warning(self) -> str:
        """Return a human-readable diagnostic warning string."""
        bx, by = self.nearest_base_xy
        return (
            f'unmasked interior obstruction: {self.count} beam(s) inside chassis footprint '
            f'(nearest {self.min_range_m:.3f} m at {self.nearest_angle_deg:.1f} deg, '
            f'base_link=({bx:.3f}, {by:.3f}))'
        )


def check_footprint_interior(
    ranges: Sequence[float],
    *,
    laser_x_m: float = DEFAULT_LASER_X_M,
    laser_y_m: float = DEFAULT_LASER_Y_M,
    x_min_m: float = DEFAULT_FOOTPRINT_X_MIN_M,
    x_max_m: float = DEFAULT_FOOTPRINT_X_MAX_M,
    y_max_m: float = DEFAULT_FOOTPRINT_Y_MAX_M,
    margin_m: float = 0.0,
) -> InteriorObstruction | None:
    """Transform unmasked valid beams to base_link and flag any point inside footprint."""
    n = len(ranges)
    if n == 0:
        return None
    x_lo = x_min_m - margin_m
    x_hi = x_max_m + margin_m
    y_hi = y_max_m + margin_m
    step_rad = 2.0 * math.pi / n

    count = 0
    best_range = math.inf
    best_angle_deg = 0.0
    best_xy = (0.0, 0.0)

    for k, r in enumerate(ranges):
        if not math.isfinite(r):
            continue
        theta = k * step_rad
        bx = laser_x_m + r * math.cos(theta)
        by = laser_y_m + r * math.sin(theta)
        if x_lo <= bx <= x_hi and abs(by) <= y_hi:
            count += 1
            if r < best_range:
                best_range = float(r)
                best_angle_deg = k * 360.0 / n
                best_xy = (bx, by)

    if count == 0:
        return None
    return InteriorObstruction(
        count=count,
        min_range_m=best_range,
        nearest_angle_deg=best_angle_deg,
        nearest_base_xy=best_xy,
    )
