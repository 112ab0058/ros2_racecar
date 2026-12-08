"""Contract tests for C30D 11-byte command encoding and 24-byte streaming feedback decoding."""

import math

import pytest

from r550_base.protocol import (
    ACCEL_SCALE,
    CMD_FRAME_SIZE,
    FEEDBACK_FRAME_SIZE,
    FRAME_HEADER,
    FRAME_TAIL,
    GYRO_SCALE,
    FeedbackStream,
    FrameError,
    bcc,
    decode_feedback,
    encode_command,
    stop_command,
)

STOP = bytes.fromhex('7B 00 00 00 00 00 00 00 00 7B 7D')
FWD_0P5 = bytes.fromhex('7B 00 00 01 F4 00 00 00 00 8E 7D')
BACK_TURN = bytes.fromhex('7B 00 00 FF 38 00 00 03 E8 57 7D')

# Synthetic feedback: vx=0.25, vy=0, wz=-0.1, accel=(0,0,16384), gyro=(0,0,3754), 12.100 V
FEEDBACK = bytes.fromhex(
    '7B 00 00 FA 00 00 FF 9C 00 00 00 00 40 00 00 00 00 00 0E AA 2F 44 6D 7D'
)

# WHEELTEC official doc feedback example
OFFICIAL_FEEDBACK = bytes.fromhex(
    '7B 00 00 9B 00 00 FF DF 00 60 00 0C 40 A8 FF FD 00 06 00 1E 5B 87 82 7D'
)

# 12 official WHEELTEC command test vectors: (hex_frame, vx_mm_s, wz_mrad_s)
OFFICIAL_COMMANDS = [
    ('7B 00 00 01 2C 00 00 00 00 56 7D', 300, 0),
    ('7B 00 00 FE D3 00 00 00 00 56 7D', -301, 0),
    ('7B 00 00 00 64 00 00 00 00 1F 7D', 100, 0),
    ('7B 00 00 FF 9C 00 00 00 00 18 7D', -100, 0),
    ('7B 00 00 00 F0 00 00 00 3E B5 7D', 240, 62),
    ('7B 00 00 00 F0 00 00 00 78 F3 7D', 240, 120),
    ('7B 00 00 00 F0 00 00 00 B0 3B 7D', 240, 176),
    ('7B 00 00 00 F0 00 00 00 E5 6E 7D', 240, 229),
    ('7B 00 00 00 F0 00 00 FF BC C8 7D', 240, -68),
    ('7B 00 00 00 F0 00 00 FF 70 04 7D', 240, -144),
    ('7B 00 00 00 F0 00 00 FF 1A 6E 7D', 240, -230),
    ('7B 00 00 00 F0 00 00 FE B5 C0 7D', 240, -331),
]


def test_bcc_xor():
    assert bcc(b'') == 0
    assert bcc(bytes([0x7B])) == 0x7B
    assert bcc(bytes([0x7B, 0x01, 0xF4])) == 0x8E


@pytest.mark.parametrize('frame_hex, vx_mm, wz_mrad', OFFICIAL_COMMANDS)
def test_official_12_command_vectors(frame_hex, vx_mm, wz_mrad):
    frame = encode_command(vx_mm / 1000.0, wz_mrad / 1000.0)
    assert len(frame) == CMD_FRAME_SIZE
    assert frame == bytes.fromhex(frame_hex)
    assert frame[0] == FRAME_HEADER
    assert frame[1] == 0x00 and frame[2] == 0x00
    assert frame[5:7] == b'\x00\x00'
    assert frame[9] == bcc(frame[:9])
    assert frame[10] == FRAME_TAIL


def test_stop_and_synthetic_commands():
    assert stop_command() == STOP
    assert encode_command(0.5, 0.0) == FWD_0P5
    assert encode_command(-0.2, 1.0) == BACK_TURN


def test_c_truncation_toward_zero():
    assert encode_command(0.0019, 0.0)[3:5] == b'\x00\x01'
    assert encode_command(-0.0019, 0.0)[3:5] == b'\xFF\xFF'


@pytest.mark.parametrize('bad', [math.nan, math.inf, -math.inf, 40.0, -40.0])
def test_invalid_command_values_raise(bad):
    with pytest.raises(ValueError):
        encode_command(bad, 0.0)
    with pytest.raises(ValueError):
        encode_command(0.0, bad)


def test_decode_official_and_synthetic_feedback():
    assert ACCEL_SCALE == 1672.0
    assert GYRO_SCALE == 3753.0

    off = decode_feedback(OFFICIAL_FEEDBACK)
    assert off.stop_flag == 0
    assert off.vx == pytest.approx(0.155)
    assert off.vy == 0.0
    assert off.wz == pytest.approx(-0.033)
    assert off.accel_x == pytest.approx(96 / 1672.0)
    assert off.accel_y == pytest.approx(12 / 1672.0)
    assert off.accel_z == pytest.approx(16552 / 1672.0)
    assert off.gyro_x == pytest.approx(-3 / 3753.0)
    assert off.gyro_y == pytest.approx(6 / 3753.0)
    assert off.gyro_z == pytest.approx(30 / 3753.0)
    assert off.voltage == pytest.approx(23.431)

    fb = decode_feedback(FEEDBACK)
    assert len(FEEDBACK) == FEEDBACK_FRAME_SIZE
    assert fb.vx == pytest.approx(0.25)
    assert fb.wz == pytest.approx(-0.1)
    assert fb.accel_z == pytest.approx(16384 / 1672.0)
    assert fb.gyro_z == pytest.approx(3754 / 3753.0)
    assert fb.voltage == pytest.approx(12.100)


@pytest.mark.parametrize('index, value, msg', [
    (0, 0x00, 'header'),
    (23, 0x00, 'tail'),
    (22, 0x00, 'BCC'),
    (3, 0xFB, 'BCC'),
])
def test_decode_rejects_bad_frames(index, value, msg):
    corrupt = bytearray(FEEDBACK)
    corrupt[index] = value
    with pytest.raises(FrameError, match=msg):
        decode_feedback(bytes(corrupt))
    with pytest.raises(FrameError, match='length'):
        decode_feedback(FEEDBACK[:-1])


def test_stream_handles_sticky_split_and_bad_checksum_resync():
    stream = FeedbackStream()
    bad_frame = bytearray(FEEDBACK)
    bad_frame[22] ^= 0xFF
    noise = bytes.fromhex('00 7B 11 7D FF')
    payload = noise + bytes(bad_frame) + FEEDBACK + OFFICIAL_FEEDBACK

    decoded = []
    for i in range(0, len(payload), 5):
        decoded.extend(stream.feed(payload[i:i + 5]))

    assert len(decoded) == 2
    assert decoded[0].vx == pytest.approx(0.25)
    assert decoded[1].vx == pytest.approx(0.155)
    assert stream.bad_frames >= 2
    assert stream.dropped_bytes >= len(noise)
    assert stream.feed(b'') == []
