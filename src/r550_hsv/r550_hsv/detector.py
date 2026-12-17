"""Pure Pillow + NumPy HSV color detection core for r550_hsv (no rclpy dependency)."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
import io
import math
from typing import Any, Iterable

import numpy as np
from PIL import Image as PilImage
from PIL import ImageDraw

# Ref: docs/REFERENCE.md#HW-C70 (C70 1280x720 camera_matrix fx and cx)
DEFAULT_FX = 822.81496
DEFAULT_CX = 584.22601
DEFAULT_PROCESSING_WIDTH = 320
DEFAULT_JPEG_QUALITY = 80

COLOR_RED = 'RED'
COLOR_GREEN = 'GREEN'
COLOR_PINK = 'PINK'

_DEBUG_COLORS = {
    COLOR_RED: (255, 64, 64),
    COLOR_GREEN: (64, 255, 64),
    COLOR_PINK: (255, 128, 200),
}


@dataclass(frozen=True, slots=True)
class HsvThreshold:
    """Hue (0..180) union ranges plus saturation/value bounds for one color class."""

    hue_ranges: tuple[tuple[float, float], ...]
    sat_min: float = 0.0
    sat_max: float = 255.0
    val_min: float = 0.0
    val_max: float = 255.0
    min_area_px: int = 20

    def mask(self, hsv: np.ndarray) -> np.ndarray:
        """Return a boolean mask for pixels inside this color threshold."""
        hue = hsv[..., 0]
        sat = hsv[..., 1]
        val = hsv[..., 2]
        hue_mask = np.zeros(hue.shape, dtype=bool)
        for hue_min, hue_max in self.hue_ranges:
            hue_mask |= (hue >= hue_min) & (hue <= hue_max)
        return (
            hue_mask
            & (sat >= self.sat_min)
            & (sat <= self.sat_max)
            & (val >= self.val_min)
            & (val <= self.val_max)
        )


@dataclass(frozen=True, slots=True)
class HsvConfig:
    """Independent thresholds for the three competition obstacle colors."""

    red: HsvThreshold
    green: HsvThreshold
    pink: HsvThreshold

    def items(self) -> Iterable[tuple[str, HsvThreshold]]:
        return (
            (COLOR_RED, self.red),
            (COLOR_GREEN, self.green),
            (COLOR_PINK, self.pink),
        )


def default_config() -> HsvConfig:
    """Factory defaults matching config/hsv_params.yaml and the console schema."""
    return HsvConfig(
        red=HsvThreshold(
            hue_ranges=((0.0, 10.0), (170.0, 180.0)),
            sat_min=120.0,
            sat_max=255.0,
            val_min=50.0,
            val_max=255.0,
            min_area_px=20,
        ),
        green=HsvThreshold(
            hue_ranges=((40.0, 85.0),),
            sat_min=80.0,
            sat_max=255.0,
            val_min=50.0,
            val_max=255.0,
            min_area_px=20,
        ),
        pink=HsvThreshold(
            hue_ranges=((140.0, 168.0),),
            sat_min=60.0,
            sat_max=255.0,
            val_min=50.0,
            val_max=255.0,
            min_area_px=20,
        ),
    )


def _param_float(params: Mapping[str, Any], name: str, default: float) -> float:
    value = params.get(name, default)
    try:
        return float(value)
    except (TypeError, ValueError):
        return float(default)


def config_from_params(params: Mapping[str, Any]) -> HsvConfig:
    """Build HsvConfig from a flat ROS parameter mapping (schema field names)."""
    defaults = default_config()
    thresholds: dict[str, HsvThreshold] = {}
    for color, default in defaults.items():
        prefix = color.lower()
        hue_ranges: list[tuple[float, float]] = []
        for index, (hue_min, hue_max) in enumerate(default.hue_ranges):
            suffix = 'hue' if index == 0 else f'hue{index + 1}'
            hue_ranges.append(
                (
                    _param_float(params, f'{prefix}_{suffix}_min', hue_min),
                    _param_float(params, f'{prefix}_{suffix}_max', hue_max),
                )
            )
        thresholds[color] = HsvThreshold(
            hue_ranges=tuple(hue_ranges),
            sat_min=_param_float(params, f'{prefix}_sat_min', default.sat_min),
            sat_max=_param_float(params, f'{prefix}_sat_max', default.sat_max),
            val_min=_param_float(params, f'{prefix}_val_min', default.val_min),
            val_max=_param_float(params, f'{prefix}_val_max', default.val_max),
            min_area_px=int(
                round(_param_float(params, f'{prefix}_min_area_px', default.min_area_px))
            ),
        )
    return HsvConfig(
        red=thresholds[COLOR_RED],
        green=thresholds[COLOR_GREEN],
        pink=thresholds[COLOR_PINK],
    )


@dataclass(frozen=True, slots=True)
class DecodedFrame:
    """Decoded RGB frame, optionally downscaled for vectorized HSV processing."""

    rgb: np.ndarray
    width: int
    height: int
    source_width: int
    source_height: int

    @property
    def source_per_processed_x(self) -> float:
        """Source-image pixels covered by one processed pixel horizontally."""
        return self.source_width / float(self.width)

    @property
    def source_per_processed_y(self) -> float:
        """Source-image pixels covered by one processed pixel vertically."""
        return self.source_height / float(self.height)


@dataclass(frozen=True, slots=True)
class ColorDetection:
    """One connected color target in source-image pixel coordinates and REP-103 azimuth."""

    color: str
    x_min: float
    y_min: float
    x_max: float
    y_max: float
    area: float
    azimuth_rad: float


def decode_compressed_image(
    data: bytes, *, processing_width: int = DEFAULT_PROCESSING_WIDTH
) -> DecodedFrame:
    """Decode a compressed JPEG into an RGB ndarray, downscaling width when requested."""
    raw = bytes(data)
    if not raw:
        raise ValueError('CompressedImage data is empty')

    with PilImage.open(io.BytesIO(raw)) as opened:
        opened.load()
        image = opened.convert('RGB')

    source_width, source_height = image.size
    if processing_width > 0 and source_width > processing_width:
        scale = processing_width / float(source_width)
        width = max(int(round(source_width * scale)), 1)
        height = max(int(round(source_height * scale)), 1)
        image = image.resize((width, height), PilImage.Resampling.BILINEAR)
    else:
        width, height = source_width, source_height

    rgb = np.asarray(image, dtype=np.uint8)
    return DecodedFrame(
        rgb=rgb,
        width=width,
        height=height,
        source_width=source_width,
        source_height=source_height,
    )


def rgb_to_hsv(rgb: np.ndarray) -> np.ndarray:
    """Vectorized RGB (HxWx3) to HSV with H in 0..180, S/V in 0..255."""
    arr = np.asarray(rgb, dtype=np.float32) / 255.0
    if arr.ndim != 3 or arr.shape[2] != 3:
        raise ValueError('rgb_to_hsv expects an HxWx3 array')

    red = arr[..., 0]
    green = arr[..., 1]
    blue = arr[..., 2]
    max_c = np.max(arr, axis=-1)
    min_c = np.min(arr, axis=-1)
    delta = max_c - min_c
    delta_safe = np.where(delta > 0.0, delta, 1.0)

    red_max = (max_c == red) & (delta > 0.0)
    green_max = (max_c == green) & (delta > 0.0) & ~red_max
    blue_max = (max_c == blue) & (delta > 0.0) & ~red_max & ~green_max

    hue = np.zeros_like(max_c)
    hue = np.where(red_max, np.mod((green - blue) / delta_safe, 6.0), hue)
    hue = np.where(green_max, (blue - red) / delta_safe + 2.0, hue)
    hue = np.where(blue_max, (red - green) / delta_safe + 4.0, hue)
    hue = hue * 30.0  # 60 degrees / 2 => 0..180

    sat = np.where(max_c > 0.0, (delta / np.where(max_c > 0.0, max_c, 1.0)) * 255.0, 0.0)
    val = max_c * 255.0
    return np.stack((hue, sat, val), axis=-1).astype(np.float32)


def _connected_components(mask: np.ndarray) -> Iterable[tuple[int, int, int, int, int]]:
    """Yield (x_min, y_min, x_max_exclusive, y_max_exclusive, area) for 8-connected blobs."""
    remaining = np.array(mask, dtype=bool, copy=True)
    height, width = remaining.shape
    ys, xs = np.nonzero(remaining)
    for start_y, start_x in zip(ys.tolist(), xs.tolist()):
        if not remaining[start_y, start_x]:
            continue
        stack = [(start_y, start_x)]
        remaining[start_y, start_x] = False
        min_x = max_x = start_x
        min_y = max_y = start_y
        area = 0
        while stack:
            y, x = stack.pop()
            area += 1
            if x < min_x:
                min_x = x
            elif x > max_x:
                max_x = x
            if y < min_y:
                min_y = y
            elif y > max_y:
                max_y = y
            y0 = y - 1 if y > 0 else 0
            y1 = y + 2 if y + 1 < height else height
            x0 = x - 1 if x > 0 else 0
            x1 = x + 2 if x + 1 < width else width
            for ny in range(y0, y1):
                for nx in range(x0, x1):
                    if remaining[ny, nx]:
                        remaining[ny, nx] = False
                        stack.append((ny, nx))
        yield min_x, min_y, max_x + 1, max_y + 1, area


def roi_pixel_bounds(
    height: int, roi_y_min_ratio: float, roi_y_max_ratio: float
) -> tuple[int, int]:
    """Return clamped half-open row bounds [y0, y1) for a vertical ROI ratio band."""
    if height <= 0:
        return 0, 0
    ratio_min = min(max(roi_y_min_ratio, 0.0), 1.0)
    ratio_max = min(max(roi_y_max_ratio, 0.0), 1.0)
    y0 = int(math.floor(ratio_min * height))
    y1 = int(math.ceil(ratio_max * height))
    return max(0, min(y0, height)), max(0, min(y1, height))


def detect_colors(
    frame: DecodedFrame,
    config: HsvConfig,
    *,
    roi_y_min_ratio: float = 0.0,
    roi_y_max_ratio: float = 1.0,
    fx: float = DEFAULT_FX,
    cx: float = DEFAULT_CX,
) -> list[ColorDetection]:
    """Detect red/green/pink connected components inside the vertical ROI."""
    if frame.height <= 0 or frame.width <= 0:
        return []
    if not (math.isfinite(fx) and fx > 0.0):
        fx = DEFAULT_FX
    if not math.isfinite(cx):
        cx = DEFAULT_CX

    y0, y1 = roi_pixel_bounds(frame.height, roi_y_min_ratio, roi_y_max_ratio)
    if y1 <= y0:
        return []

    hsv = rgb_to_hsv(frame.rgb[y0:y1])
    detections: list[ColorDetection] = []
    for color, threshold in config.items():
        mask = threshold.mask(hsv)
        for x_min, comp_y_min, x_max_excl, comp_y_max_excl, area in _connected_components(mask):
            if area < threshold.min_area_px:
                continue
            bbox_width = x_max_excl - x_min
            u_center = (x_min + bbox_width / 2.0) * frame.source_per_processed_x
            azimuth_rad = -math.atan((u_center - cx) / fx)
            detections.append(
                ColorDetection(
                    color=color,
                    x_min=x_min * frame.source_per_processed_x,
                    y_min=(comp_y_min + y0) * frame.source_per_processed_y,
                    x_max=x_max_excl * frame.source_per_processed_x,
                    y_max=(comp_y_max_excl + y0) * frame.source_per_processed_y,
                    area=float(area)
                    * frame.source_per_processed_x
                    * frame.source_per_processed_y,
                    azimuth_rad=azimuth_rad,
                )
            )
    detections.sort(key=lambda det: det.x_min)
    return detections


def render_debug_jpeg(
    frame: DecodedFrame,
    detections: Iterable[ColorDetection],
    *,
    roi_y_min_ratio: float = 0.0,
    roi_y_max_ratio: float = 1.0,
    jpeg_quality: int = DEFAULT_JPEG_QUALITY,
) -> bytes:
    """Draw ROI lines and detection boxes/labels on the processed frame and encode JPEG."""
    image = PilImage.fromarray(frame.rgb, mode='RGB')
    draw = ImageDraw.Draw(image)
    width, height = frame.width, frame.height

    roi_y_min, roi_y_max_excl = roi_pixel_bounds(height, roi_y_min_ratio, roi_y_max_ratio)
    roi_y_max_line = max(roi_y_min, roi_y_max_excl - 1)
    draw.line([(0, roi_y_min), (width, roi_y_min)], fill=(255, 255, 0), width=1)
    draw.line([(0, roi_y_max_line), (width, roi_y_max_line)], fill=(255, 255, 0), width=1)

    processed_per_source_x = 1.0 / frame.source_per_processed_x
    processed_per_source_y = 1.0 / frame.source_per_processed_y
    for det in detections:
        color = _DEBUG_COLORS.get(det.color, (255, 255, 255))
        x0 = max(0, min(width - 1, int(round(det.x_min * processed_per_source_x))))
        y0 = max(0, min(height - 1, int(round(det.y_min * processed_per_source_y))))
        x1 = max(0, min(width - 1, int(round(det.x_max * processed_per_source_x))))
        y1 = max(0, min(height - 1, int(round(det.y_max * processed_per_source_y))))
        draw.rectangle([x0, y0, x1, y1], outline=color, width=2)
        label = f'{det.color} {math.degrees(det.azimuth_rad):+.0f}deg'
        draw.text((x0, max(0, y0 - 11)), label, fill=color)

    quality = int(min(max(jpeg_quality, 1), 100))
    buf = io.BytesIO()
    image.save(buf, format='JPEG', quality=quality)
    return buf.getvalue()
