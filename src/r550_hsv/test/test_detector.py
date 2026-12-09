"""Tests for the pure Pillow + NumPy HSV detection core."""

from __future__ import annotations

import colorsys
import io
import math

import numpy as np
from PIL import Image as PilImage
import pytest

from r550_hsv.detector import (
    COLOR_GREEN,
    COLOR_PINK,
    COLOR_RED,
    HsvThreshold,
    config_from_params,
    decode_compressed_image,
    default_config,
    detect_colors,
    render_debug_jpeg,
)

FX = 800.0
CX = 320.0


def _hsv_rgb(hue_deg: float, sat: float, val: float) -> tuple[int, int, int]:
    rgb = colorsys.hsv_to_rgb((hue_deg % 360.0) / 360.0, sat, val)
    return tuple(int(round(channel * 255.0)) for channel in rgb)


def _make_rgb(
    width: int = 640,
    height: int = 360,
    boxes: tuple[tuple[tuple[int, int, int, int], tuple[int, int, int]], ...] = (),
) -> np.ndarray:
    rgb = np.full((height, width, 3), 30, dtype=np.uint8)
    for (x0, y0, x1, y1), color in boxes:
        rgb[y0:y1, x0:x1] = np.asarray(color, dtype=np.uint8)
    return rgb


def _encode_jpeg(rgb: np.ndarray, quality: int = 95) -> bytes:
    buf = io.BytesIO()
    PilImage.fromarray(rgb, mode='RGB').save(buf, format='JPEG', quality=quality)
    return buf.getvalue()


def _decode_one(raw: bytes):
    frame = decode_compressed_image(raw, processing_width=0)
    return frame, detect_colors(frame, default_config(), fx=FX, cx=CX)


def test_red_dual_hue_ranges_and_rep103_azimuth_sign() -> None:
    red_low = _hsv_rgb(2.0, 1.0, 1.0)
    red_high = _hsv_rgb(350.0, 1.0, 1.0)
    rgb = _make_rgb(
        boxes=(
            ((80, 120, 160, 200), red_low),
            ((480, 120, 560, 200), red_high),
        )
    )

    frame, detections = _decode_one(_encode_jpeg(rgb))
    reds = [det for det in detections if det.color == COLOR_RED]
    assert len(reds) == 2

    left, right = sorted(reds, key=lambda det: det.x_min)
    assert left.x_min == pytest.approx(80, abs=5)
    assert right.x_min == pytest.approx(480, abs=5)

    # REP-103: objects left of the principal point have positive azimuth.
    assert left.azimuth_rad > 0.0
    assert right.azimuth_rad < 0.0
    assert left.azimuth_rad == pytest.approx(
        -math.atan((((left.x_min + left.x_max) / 2.0) - CX) / FX), abs=1e-6
    )
    assert right.azimuth_rad == pytest.approx(
        -math.atan((((right.x_min + right.x_max) / 2.0) - CX) / FX), abs=1e-6
    )
    assert frame.width == 640 and frame.height == 360


def test_detects_green_and_pink_with_default_thresholds() -> None:
    green = _hsv_rgb(120.0, 0.9, 0.9)
    pink = _hsv_rgb(320.0, 0.65, 0.95)
    rgb = _make_rgb(
        boxes=(
            ((60, 100, 140, 180), green),
            ((500, 100, 580, 180), pink),
        )
    )

    _, detections = _decode_one(_encode_jpeg(rgb))
    colors = {det.color for det in detections}
    assert colors == {COLOR_GREEN, COLOR_PINK}
    assert all(det.area > 0.0 for det in detections)
    by_color = {det.color: det for det in detections}
    # REP-103: left-of-center green is positive, right-of-center pink is negative.
    assert by_color[COLOR_GREEN].azimuth_rad > 0.0
    assert by_color[COLOR_PINK].azimuth_rad < 0.0


def test_roi_clip_excludes_detections_outside_vertical_band() -> None:
    red = _hsv_rgb(0.0, 1.0, 1.0)
    rgb = _make_rgb(boxes=(((200, 10, 280, 60), red),))
    frame = decode_compressed_image(_encode_jpeg(rgb), processing_width=0)

    assert detect_colors(frame, default_config(), fx=FX, cx=CX)
    assert not detect_colors(
        frame,
        default_config(),
        fx=FX,
        cx=CX,
        roi_y_min_ratio=0.5,
        roi_y_max_ratio=1.0,
    )


def test_min_area_filters_small_noise_pixels() -> None:
    red = _hsv_rgb(0.0, 1.0, 1.0)
    rgb = _make_rgb(boxes=(((200, 150, 215, 165), red),))
    frame = decode_compressed_image(_encode_jpeg(rgb), processing_width=0)

    config = default_config()
    noisy = config_from_params(
        {
            'red_hue_min': 0.0,
            'red_hue_max': 10.0,
            'red_hue2_min': 170.0,
            'red_hue2_max': 180.0,
            'red_min_area_px': 500,
        }
    )
    assert any(det.color == COLOR_RED for det in detect_colors(frame, config, fx=FX, cx=CX))
    assert not detect_colors(frame, noisy, fx=FX, cx=CX)


def test_debug_renderer_encodes_valid_jpeg_with_annotations() -> None:
    red = _hsv_rgb(0.0, 1.0, 1.0)
    rgb = _make_rgb(boxes=(((260, 120, 380, 240), red),))
    frame = decode_compressed_image(_encode_jpeg(rgb), processing_width=320)
    detections = detect_colors(frame, default_config(), fx=FX, cx=CX)
    assert detections

    raw = render_debug_jpeg(
        frame,
        detections,
        roi_y_min_ratio=0.1,
        roi_y_max_ratio=0.9,
        jpeg_quality=85,
    )
    assert raw[:2] == b'\xff\xd8'
    with PilImage.open(io.BytesIO(raw)) as image:
        assert image.format == 'JPEG'
        assert image.size == (frame.width, frame.height)
        annotated = np.asarray(image.convert('RGB'), dtype=np.int16)
    original = np.asarray(frame.rgb, dtype=np.int16)
    assert np.abs(annotated - original).sum() > 0


def test_config_from_params_applies_red_dual_ranges_and_invalid_fallback() -> None:
    config = config_from_params(
        {
            'red_hue_min': 5.0,
            'red_hue_max': 15.0,
            'red_hue2_min': 160.0,
            'red_hue2_max': 175.0,
            'red_sat_min': 200.0,
            'red_val_max': 240.0,
            'red_min_area_px': 42,
            'green_hue_min': 'not-a-number',
        }
    )
    assert config.red.hue_ranges == ((5.0, 15.0), (160.0, 175.0))
    assert config.red.sat_min == 200.0
    assert config.red.val_max == 240.0
    assert config.red.min_area_px == 42
    # Invalid values fall back to factory defaults instead of raising.
    assert config.green.hue_ranges == default_config().green.hue_ranges


def test_threshold_mask_is_empty_when_min_exceeds_max() -> None:
    hsv = np.asarray([[[10.0, 200.0, 200.0]]], dtype=np.float32)
    threshold = HsvThreshold(hue_ranges=((20.0, 10.0),))
    assert not threshold.mask(hsv).any()
