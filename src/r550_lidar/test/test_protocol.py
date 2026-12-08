"""Contract tests for r550_lidar pure-logic N10P protocol, binning, masking, and footprint self-check."""

from __future__ import annotations

import ast
import math
import pathlib

import pytest

from r550_lidar.protocol import (
    DEFAULT_BINS,
    DEFAULT_MASK_SECTORS_DEG,
    DEFAULT_RANGE_OFFSET_M,
    InteriorObstruction,
    PACKET_SIZE,
    PacketError,
    PacketStream,
    ScanAssembler,
    check_footprint_interior,
    checksum,
    decode_packet,
    encode_packet,
    lidar_deg_to_ros_rad,
    mask_ranges,
    parse_sectors,
)


# Recorded from N10P on 2026-10-17: wall at ~2.6-2.8 m, two slots with distance 0 (no return).
REAL_PACKET = bytes.fromhex(
    'a5 5a 6c 10 46 26 f8 0a 41 4d 00 00 00 0a 43 51 00 00 00 0a 4b 45 00 00 00 0a 4e 44'
    ' 00 00 00 0a 5e 40 00 00 00 0a 63 43 00 00 00 0a 76 44 00 00 00 0b 16 5d 00 00 00'
    ' 0b 1b 73 00 00 00 0b 21 41 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 0a e7 39'
    ' 00 00 00 0a e6 18 00 00 00 0a cf 43 00 00 00 0a d4 20 00 00 00 00 02 2a f3 56'
)


def test_real_packet_decode():
    pkt = decode_packet(REAL_PACKET)
    assert REAL_PACKET[2] == PACKET_SIZE
    assert REAL_PACKET[3] == 16
    assert (pkt.start_deg, pkt.end_deg) == (99.76, 109.95)
    assert len(pkt.points) == 14
    assert pkt.points[0][1:] == (2.625, 0x4D)
    assert pkt.points[-1][1] == pytest.approx(2.772)
    assert pkt.points[-1][0] == pytest.approx(109.95)
    assert pkt.points[-1][2] == 0x20
    assert pkt.echo2 == []


@pytest.mark.parametrize('index, pattern', [
    (0, 'header'),
    (107, 'checksum'),
    (9, 'checksum'),
])
def test_bad_packet_rejected(index, pattern):
    raw = bytearray(REAL_PACKET)
    raw[index] ^= 0x55
    with pytest.raises(PacketError, match=pattern):
        decode_packet(bytes(raw))
    with pytest.raises(PacketError, match='length'):
        decode_packet(bytes(raw[:-1]))


def test_checksum_low_byte():
    assert checksum(b'\xff\x02') == 0x01


FULL_MM = [1000 + 10 * n for n in range(16)]


def test_encode_decode_roundtrip_and_second_echo():
    second = [None] * 16
    second[3] = 1500
    raw = encode_packet(0.0, 15.0, FULL_MM, intensity=80, echo2_mm=second, intensity2=12)
    assert len(raw) == PACKET_SIZE
    pkt = decode_packet(raw)
    assert (pkt.start_deg, pkt.end_deg) == (0.0, 15.0)
    assert len(pkt.points) == 16
    assert [p[2] for p in pkt.points] == [80] * 16
    assert pkt.echo2 == [(3.0, 1.5, 12)]


def test_no_return_zero_and_ffff_preserve_slot_angles():
    dists = list(FULL_MM)
    dists[1] = 0
    dists[2] = None  # encodes 0xFFFF
    dists[14] = 0
    pkt = decode_packet(encode_packet(0.0, 15.0, dists))
    assert len(pkt.points) == 13
    assert [p[0] for p in pkt.points[:3]] == pytest.approx([0.0, 3.0, 4.0])
    assert [p[0] for p in pkt.points[-2:]] == pytest.approx([13.0, 15.0])


def test_packet_across_360_wrap():
    pkt = decode_packet(encode_packet(355.0, 7.5, FULL_MM))
    assert pkt.points[0][0] == pytest.approx(355.0)
    assert pkt.points[-1][0] == pytest.approx(7.5)
    assert pkt.points[8][0] == pytest.approx((355.0 + 8 * 12.5 / 15.0) % 360.0)


def test_cw_lidar_to_ccw_ros_rad():
    assert lidar_deg_to_ros_rad(0.0) == pytest.approx(0.0)
    assert lidar_deg_to_ros_rad(90.0) == pytest.approx(math.radians(270.0))
    assert lidar_deg_to_ros_rad(270.0) == pytest.approx(math.radians(90.0))
    assert lidar_deg_to_ros_rad(10.0, offset_deg=10.0) == pytest.approx(0.0)


def test_packet_stream_noisy_bytes_split_header_and_corrupt_packet():
    good1 = encode_packet(10.0, 25.0, FULL_MM)
    corrupt = bytearray(encode_packet(25.0, 40.0, FULL_MM))
    corrupt[15] ^= 0xAA  # invalid checksum, valid header
    good2 = encode_packet(40.0, 55.0, FULL_MM)
    # Leading garbage + split A5|5A header on chunk boundary + corrupt packet + good2
    stream_bytes = b'\x11\x22\xa5\x33' + good1 + bytes(corrupt) + good2
    stream = PacketStream()
    got = []
    for i in range(0, len(stream_bytes), 7):
        got.extend(stream.feed(stream_bytes[i:i + 7]))
    assert len(got) == 2
    assert got[0].start_deg == pytest.approx(10.0)
    assert got[1].start_deg == pytest.approx(40.0)
    assert stream.bad_packets >= 1
    assert stream.dropped_bytes >= 4


def _make_revolution(dist_mm: int | list[int | None], intensity: int = 100,
                     echo2_mm: int | list[int | None] | None = None, intensity2: int = 0):
    pkts = []
    for k in range(24):
        d1 = [dist_mm] * 16 if isinstance(dist_mm, int) or dist_mm is None else dist_mm
        d2 = ([echo2_mm] * 16 if isinstance(echo2_mm, int) else echo2_mm)
        pkts.append(decode_packet(encode_packet(
            15.0 * k, 15.0 * k + 14.0, d1,
            intensity=intensity, echo2_mm=d2, intensity2=intensity2,
        )))
    return pkts


def test_scan_assembler_drops_partial_first_rev_and_bins_480():
    asm = ScanAssembler(bins=DEFAULT_BINS, range_offset=0.0)
    partial_first = _make_revolution(2000)[10:]  # starts mid-revolution at 150 deg
    full_second = _make_revolution(2000)
    wrap_start_third = _make_revolution(2000)[:1]
    outs = [asm.add(pkt) for pkt in partial_first + full_second + wrap_start_third]
    done = [o for o in outs if o is not None]
    assert len(done) == 1
    ranges = done[0]
    assert len(ranges) == 480
    assert sum(math.isfinite(r) for r in ranges) > 300
    assert all(r == pytest.approx(2.0) for r in ranges if math.isfinite(r))


def test_scan_assembler_range_offset_applied_before_limits():
    asm = ScanAssembler(bins=480, range_min=0.1, range_max=1.0, range_offset=DEFAULT_RANGE_OFFSET_M)
    # 120 mm - 36 mm = 84 mm < 0.1 m -> dropped (inf)
    # 1020 mm - 36 mm = 984 mm <= 1.0 m -> kept
    pkts_drop = _make_revolution(120) * 3
    done_drop = [o for o in (asm.add(p) for p in pkts_drop) if o is not None][0]
    assert not any(math.isfinite(r) for r in done_drop)

    asm2 = ScanAssembler(bins=480, range_min=0.1, range_max=1.0, range_offset=DEFAULT_RANGE_OFFSET_M)
    pkts_keep = _make_revolution(1020, intensity=90, echo2_mm=2036, intensity2=7) * 3
    done_keep = [o for o in (asm2.add(p) for p in pkts_keep) if o is not None][0]
    hit = [k for k, r in enumerate(done_keep) if math.isfinite(r)]
    assert len(hit) > 300
    assert all(done_keep[k] == pytest.approx(0.984) for k in hit)
    assert all(asm2.intensities[k] == 90.0 for k in hit)
    assert all(asm2.intensities[k] == 0.0 for k, r in enumerate(done_keep) if not math.isfinite(r))
    # echo2: 2.036 - 0.036 = 2.0 > range_max=1.0 -> dropped in this test
    assert not any(math.isfinite(r) for r in asm2.ranges2)


def test_scan_assembler_nearer_point_keeps_its_intensity_and_echo2_offset():
    asm = ScanAssembler(bins=480, range_min=0.1, range_max=25.0, range_offset=0.036)
    # Build packet 0 with two points landing in bin 0 (0.0 deg and 0.2 deg; bin width = 0.75 deg)
    # Packet 0: 0.0..3.0 deg (step = 0.2 deg -> slots 0 and 1 both map to bin 0)
    d1 = [None] * 16
    d1[0] = 1536  # 1.500 m after offset
    d1[1] = 1036  # 1.000 m after offset (nearer)
    d2 = [None] * 16
    d2[0] = 2036  # 2.000 m after offset
    p_bin0 = decode_packet(encode_packet(0.0, 3.0, d1, intensity=88, echo2_mm=d2, intensity2=15))
    filler = [
        decode_packet(encode_packet(15.0 * k, 15.0 * k + 14.0, [2000] * 16))
        for k in range(1, 24)
    ]
    rev0 = _make_revolution(2000)
    rev1 = [p_bin0] + filler
    rev2 = _make_revolution(2000)[:1]
    done = [o for o in (asm.add(p) for p in rev0 + rev1 + rev2) if o is not None][0]
    assert done[0] == pytest.approx(1.0)
    assert asm.intensities[0] == 88.0
    assert asm.ranges2[0] == pytest.approx(2.0)
    assert asm.intensities2[0] == 15.0


def test_parse_sectors_and_mask_ranges_default_and_wrap():
    assert parse_sectors('') == []
    sectors = parse_sectors(DEFAULT_MASK_SECTORS_DEG)
    assert sectors == [(168.0, 181.0), (184.0, 222.0)]

    ranges_480 = [2.0] * 480
    masked = mask_ranges(ranges_480, sectors)
    # Beam k = 240 is 180.0 deg (inside 168:181), beam k = 244 is 183.0 deg (gap between 181 and 184)
    # beam k = 260 is 195.0 deg (inside 184:222), beam k = 0 is 0.0 deg (unmasked)
    assert math.isinf(masked[240])
    assert masked[244] == pytest.approx(2.0)
    assert math.isinf(masked[260])
    assert masked[0] == pytest.approx(2.0)
    assert ranges_480[240] == pytest.approx(2.0)  # input list not mutated

    # Wrap-around sector 350:10 on 8-beam scan (0, 45, ..., 315)
    wrapped = mask_ranges([1.0] * 8, parse_sectors('300:50'))
    assert [math.isinf(r) for r in wrapped] == [True, True, False, False, False, False, False, True]


def test_footprint_interior_self_check_detects_unmasked_and_ignores_masked():
    # Clean room scan at 1.0 m everywhere -> outside footprint
    ranges = [1.0] * 480
    assert check_footprint_interior(ranges) is None

    # Masked rear post at 180 deg (beam 240, r = 0.14 m -> base_link x = 0.13 - 0.14 = -0.01 m)
    # After mask_ranges with default sectors, beam 240 is inf -> must NOT trigger warning!
    with_rear_post = list(ranges)
    with_rear_post[240] = 0.14
    masked = mask_ranges(with_rear_post, parse_sectors(DEFAULT_MASK_SECTORS_DEG))
    assert check_footprint_interior(masked) is None

    # Unmasked obstruction in front (beam 0 = 0 deg, r = 0.105 m -> base_link (0.235, 0.0))
    # Inside x in [-0.031, 0.240], |y| <= 0.095 -> MUST trigger warning!
    with_front_cable = list(masked)
    with_front_cable[0] = 0.105
    obstruction = check_footprint_interior(with_front_cable)
    assert isinstance(obstruction, InteriorObstruction)
    assert obstruction.count == 1
    assert obstruction.min_range_m == pytest.approx(0.105)
    assert obstruction.nearest_angle_deg == pytest.approx(0.0)
    assert obstruction.nearest_base_xy[0] == pytest.approx(0.235)
    assert obstruction.nearest_base_xy[1] == pytest.approx(0.0)
    assert '0.105' in obstruction.format_warning()

    # Point just outside front bumper at r = 0.12 m -> base_link x = 0.250 > 0.240:
    # clear with margin=0.0, detected with margin=0.02
    just_outside = list(masked)
    just_outside[0] = 0.120
    assert check_footprint_interior(just_outside, margin_m=0.0) is None
    with_margin = check_footprint_interior(just_outside, margin_m=0.02)
    assert with_margin is not None
    assert with_margin.count == 1


def test_protocol_module_has_zero_rclpy_or_serial_imports():
    proto_path = pathlib.Path(__file__).resolve().parent.parent / 'r550_lidar' / 'protocol.py'
    tree = ast.parse(proto_path.read_text(encoding='utf-8'))
    imported = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            imported.update(alias.name.split('.')[0] for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module:
            imported.add(node.module.split('.')[0])
    assert 'rclpy' not in imported
    assert 'serial' not in imported




