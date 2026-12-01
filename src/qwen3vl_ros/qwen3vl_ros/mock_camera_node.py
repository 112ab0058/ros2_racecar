"""
ROS 2 mock_camera publisher emitting JPEG sensor_msgs/msg/CompressedImage frames.

Defaults:
- Topic: ``/camera/image/compressed`` (``sensor_msgs/msg/CompressedImage``, ``format='jpeg'``)
- Resolution & rate: ``640x480`` at ``30.0`` Hz
- ``frame_id``: ``camera``
- ``jpeg_quality``: ``85`` (integer ``1..100``)
"""

from datetime import datetime, timezone
import io
import math
import os
from typing import Any

import cv2
import numpy as np
from PIL import Image as PilImage, UnidentifiedImageError
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import CompressedImage

_BASE_WIDTH = 640
_BASE_HEIGHT = 480
_DEFAULT_TOPIC = '/camera/image/compressed'
_DEFAULT_JPEG_QUALITY = 85


def _validate_positive_float(name: str, value: Any) -> float:
    """Validate that value is a strict finite number > 0 and return float."""
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        raise ValueError(f'{name} must be a finite number > 0, got {value!r}')
    num = float(value)
    if not math.isfinite(num) or num <= 0.0:
        raise ValueError(f'{name} must be > 0, got {value!r}')
    return num


def _validate_int_range(
    name: str,
    value: Any,
    *,
    min_val: int,
    max_val: int | None = None,
) -> int:
    """Validate that value is a strict int (non-bool) within [min_val, max_val]."""
    if not isinstance(value, int) or isinstance(value, bool):
        raise ValueError(f'{name} must be an integer, got {value!r}')
    if value < min_val or (max_val is not None and value > max_val):
        bounds = f'between {min_val} and {max_val}' if max_val is not None else f'>= {min_val}'
        raise ValueError(f'{name} must be {bounds}, got {value!r}')
    return int(value)


class MockCameraNode(Node):
    """Publishes synthetic or looping media frames as JPEG CompressedImage."""

    def __init__(self, *, parameter_overrides: list[Parameter] | None = None) -> None:
        super().__init__('mock_camera', parameter_overrides=parameter_overrides)
        self._video_cap: cv2.VideoCapture | None = None
        try:
            self._init_node()
        except Exception:
            self.shutdown()
            self.destroy_node()
            raise

    def _init_node(self) -> None:
        dynamic_desc = ParameterDescriptor(dynamic_typing=True)

        self.declare_parameter('image_topic', _DEFAULT_TOPIC)
        self.declare_parameter('media_path', '')
        self.declare_parameter('framerate', 30.0, dynamic_desc)
        self.declare_parameter('image_width', _BASE_WIDTH, dynamic_desc)
        self.declare_parameter('image_height', _BASE_HEIGHT, dynamic_desc)
        self.declare_parameter('frame_id', 'camera')
        self.declare_parameter('jpeg_quality', _DEFAULT_JPEG_QUALITY, dynamic_desc)

        image_topic = str(self.get_parameter('image_topic').value)
        self._media_path = str(self.get_parameter('media_path').value).strip()
        self._framerate = _validate_positive_float(
            'framerate', self.get_parameter('framerate').value
        )
        self._width = _validate_int_range(
            'image_width', self.get_parameter('image_width').value, min_val=1
        )
        self._height = _validate_int_range(
            'image_height', self.get_parameter('image_height').value, min_val=1
        )
        self._frame_id = str(self.get_parameter('frame_id').value)
        self._jpeg_quality = _validate_int_range(
            'jpeg_quality',
            self.get_parameter('jpeg_quality').value,
            min_val=1,
            max_val=100,
        )

        self._frame_count = 0
        self._static_image_rgb: np.ndarray | None = None

        if self._media_path:
            self._init_media_source(self._media_path)

        self._image_pub = self.create_publisher(CompressedImage, image_topic, 10)
        self._timer = self.create_timer(1.0 / self._framerate, self._on_timer)

    def _init_media_source(self, media_path: str) -> None:
        if not os.path.isfile(media_path):
            raise FileNotFoundError(f'Media file does not exist: {media_path}')

        try:
            with PilImage.open(media_path) as img:
                if not getattr(img, 'is_animated', False):
                    rgb_img = img.convert('RGB')
                    if rgb_img.size != (self._width, self._height):
                        rgb_img = rgb_img.resize(
                            (self._width, self._height),
                            PilImage.Resampling.BILINEAR,
                        )
                    self._static_image_rgb = np.asarray(rgb_img, dtype=np.uint8)
                    return
        except (UnidentifiedImageError, OSError):
            pass

        cap = cv2.VideoCapture(media_path)
        if not cap.isOpened():
            cap.release()
            raise RuntimeError(f'Failed to open media file as image or video: {media_path}')
        self._video_cap = cap

    def _bgr_to_sized_rgb(self, bgr: np.ndarray) -> np.ndarray:
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        if rgb.shape[1] != self._width or rgb.shape[0] != self._height:
            rgb = cv2.resize(rgb, (self._width, self._height), interpolation=cv2.INTER_LINEAR)
        return rgb

    def _read_video_frame(self) -> np.ndarray:
        assert self._video_cap is not None
        ret, bgr = self._video_cap.read()
        if not ret:
            self._video_cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
            ret, bgr = self._video_cap.read()
        if not ret:
            self._video_cap.release()
            self._video_cap = cv2.VideoCapture(self._media_path)
            ret, bgr = self._video_cap.read()
        if not ret or bgr is None:
            raise RuntimeError(f'Failed to read frame from video: {self._media_path}')
        return self._bgr_to_sized_rgb(bgr)

    def _render_synthetic_frame(self, stamp_ns: int) -> np.ndarray:
        """Render an RGB synthetic frame with live timestamp and frame counter."""
        frame = np.zeros((self._height, self._width, 3), dtype=np.uint8)
        frame[:, :, 0] = 24
        frame[:, :, 1] = 36
        frame[:, :, 2] = 54

        bar_x = int((self._frame_count * 7) % max(self._width - 20, 1))
        cv2.rectangle(
            frame,
            (bar_x, max(self._height - 24, 0)),
            (min(bar_x + 20, self._width - 1), self._height - 1),
            (60, 180, 240),
            -1,
        )

        scale = max(min(self._width / 640.0, self._height / 480.0), 0.4)
        thickness = max(int(round(1.5 * scale)), 1)
        ts_str = datetime.fromtimestamp(
            stamp_ns / 1_000_000_000.0, tz=timezone.utc
        ).strftime('%Y-%m-%d %H:%M:%S.%f')[:-3] + ' UTC'

        cv2.putText(
            frame,
            f'mock_camera {self._width}x{self._height}',
            (16, max(int(40 * scale), 20)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7 * scale,
            (220, 230, 245),
            thickness,
            cv2.LINE_AA,
        )
        cv2.putText(
            frame,
            f'Frame: {self._frame_count}',
            (16, max(int(90 * scale), 40)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8 * scale,
            (100, 240, 160),
            thickness,
            cv2.LINE_AA,
        )
        cv2.putText(
            frame,
            ts_str,
            (16, max(int(140 * scale), 60)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65 * scale,
            (255, 210, 100),
            thickness,
            cv2.LINE_AA,
        )
        return frame

    def _next_rgb_frame(self, stamp_ns: int) -> np.ndarray:
        """Return the next RGB frame from media playback or synthetic generator."""
        if self._static_image_rgb is not None:
            return self._static_image_rgb
        if self._video_cap is not None:
            return self._read_video_frame()
        return self._render_synthetic_frame(stamp_ns)

    def shutdown(self) -> None:
        """Release open media capture handles."""
        if self._video_cap is not None:
            self._video_cap.release()
            self._video_cap = None

    def _on_timer(self) -> None:
        now = self.get_clock().now()
        stamp_msg = now.to_msg()
        rgb = self._next_rgb_frame(now.nanoseconds)
        self._frame_count += 1

        buf = io.BytesIO()
        PilImage.fromarray(rgb, mode='RGB').save(
            buf, format='JPEG', quality=self._jpeg_quality
        )

        msg = CompressedImage()
        msg.header.stamp = stamp_msg
        msg.header.frame_id = self._frame_id
        msg.format = 'jpeg'
        msg.data = buf.getvalue()
        self._image_pub.publish(msg)


def main(args=None) -> None:
    """Entry point for the mock_camera executable."""
    rclpy.init(args=args)
    node = MockCameraNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
