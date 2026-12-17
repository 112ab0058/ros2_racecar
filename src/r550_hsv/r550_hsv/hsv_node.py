"""Read-only HSV color detection ROS 2 node (/r550_hsv)."""

from __future__ import annotations

import math

from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, CompressedImage

from r550_msgs.msg import ColorDetection, ColorDetectionArray

from r550_hsv.detector import (
    DEFAULT_CX,
    DEFAULT_FX,
    DEFAULT_JPEG_QUALITY,
    DEFAULT_PROCESSING_WIDTH,
    HsvConfig,
    HsvThreshold,
    config_from_params,
    decode_compressed_image,
    default_config,
    detect_colors,
    render_debug_jpeg,
)

HSV_LIMIT = 255.0
HUE_LIMIT = 180.0
# Ref: docs/REFERENCE.md#HW-C70 (C70 native 1280x720 max width)
MAX_PROCESSING_WIDTH = 1280


def _color_parameter_defaults(color: str, threshold: HsvThreshold) -> dict[str, object]:
    prefix = color.lower()
    defaults: dict[str, object] = {}
    for index, (hue_min, hue_max) in enumerate(threshold.hue_ranges):
        suffix = 'hue' if index == 0 else f'hue{index + 1}'
        defaults[f'{prefix}_{suffix}_min'] = float(hue_min)
        defaults[f'{prefix}_{suffix}_max'] = float(hue_max)
    defaults.update(
        {
            f'{prefix}_sat_min': float(threshold.sat_min),
            f'{prefix}_sat_max': float(threshold.sat_max),
            f'{prefix}_val_min': float(threshold.val_min),
            f'{prefix}_val_max': float(threshold.val_max),
            f'{prefix}_min_area_px': int(threshold.min_area_px),
        }
    )
    return defaults


def _default_parameter_spec() -> dict[str, tuple[str, object]]:
    """Return {name: (ros_type, default)} for every declared node parameter."""
    defaults = default_config()
    spec: dict[str, tuple[str, object]] = {
        'image_topic': ('string', '/camera/image/compressed'),
        'camera_info_topic': ('string', '/camera/camera_info'),
        'detections_topic': ('string', '/hsv/detections'),
        'debug_topic': ('string', '/hsv/debug/compressed'),
        'processing_width': ('integer', DEFAULT_PROCESSING_WIDTH),
        'publish_debug_image': ('bool', False),
        'roi_y_min_ratio': ('double', 0.0),
        'roi_y_max_ratio': ('double', 1.0),
        'jpeg_quality': ('integer', DEFAULT_JPEG_QUALITY),
    }
    for color, threshold in defaults.items():
        for name, value in _color_parameter_defaults(color, threshold).items():
            spec[name] = ('integer' if isinstance(value, int) else 'double', value)
    return spec


def _param_error(name: str, value: object) -> str | None:
    """Return a human-readable rejection reason for an invalid parameter value."""
    if name in ('image_topic', 'camera_info_topic', 'detections_topic', 'debug_topic'):
        if not isinstance(value, str) or not value.strip():
            return f'{name} must be a non-empty topic name'
        return None
    if name == 'publish_debug_image':
        if not isinstance(value, bool):
            return f'{name} must be a boolean'
        return None
    if name == 'processing_width':
        if isinstance(value, bool) or not isinstance(value, int) or not (80 <= value <= MAX_PROCESSING_WIDTH):
            return f'{name} must be an integer in [80, {MAX_PROCESSING_WIDTH}]'
        return None
    if name == 'jpeg_quality':
        if isinstance(value, bool) or not isinstance(value, int) or not (10 <= value <= 100):
            return f'{name} must be an integer in [10, 100]'
        return None
    if name in ('roi_y_min_ratio', 'roi_y_max_ratio'):
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            return f'{name} must be a number in [0.0, 1.0]'
        if not math.isfinite(float(value)) or not (0.0 <= float(value) <= 1.0):
            return f'{name} must be a number in [0.0, 1.0]'
        return None
    if name.endswith('_min_area_px'):
        if isinstance(value, bool) or not isinstance(value, int) or value < 1:
            return f'{name} must be a positive integer'
        return None
    if name.endswith(('_sat_min', '_sat_max', '_val_min', '_val_max')):
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            return f'{name} must be a number in [0.0, 255.0]'
        if not math.isfinite(float(value)) or not (0.0 <= float(value) <= HSV_LIMIT):
            return f'{name} must be a number in [0.0, 255.0]'
        return None
    if name.endswith(('_hue_min', '_hue_max', '_hue2_min', '_hue2_max')):
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            return f'{name} must be a number in [0.0, 180.0]'
        if not math.isfinite(float(value)) or not (0.0 <= float(value) <= HUE_LIMIT):
            return f'{name} must be a number in [0.0, 180.0]'
        return None
    return None


class HsvNode(Node):
    """Subscribe to shared compressed images and publish color detections."""

    def __init__(self) -> None:
        super().__init__('r550_hsv')
        parameter_spec = _default_parameter_spec()
        self._param_names = tuple(parameter_spec)
        for name, (ros_type, default) in parameter_spec.items():
            self.declare_parameter(name, default)

        image_topic = str(self.get_parameter('image_topic').value)
        camera_info_topic = str(self.get_parameter('camera_info_topic').value)
        detections_topic = str(self.get_parameter('detections_topic').value)
        debug_topic = str(self.get_parameter('debug_topic').value)

        self._detections_pub = self.create_publisher(
            ColorDetectionArray, detections_topic, 10
        )
        self._debug_pub = self.create_publisher(CompressedImage, debug_topic, 1)

        self._fx = DEFAULT_FX
        self._cx = DEFAULT_CX
        self._camera_info_width = 0

        self.create_subscription(CompressedImage, image_topic, self._on_image, 1)
        self.create_subscription(CameraInfo, camera_info_topic, self._on_camera_info, 10)
        self.add_on_set_parameters_callback(self._on_set_parameters)
        self.get_logger().info(
            f'r550_hsv listening on {image_topic}; publishing {detections_topic}'
        )

    def _current_config(self) -> HsvConfig:
        values = {name: self.get_parameter(name).value for name in self._param_names}
        return config_from_params(values)

    def _on_set_parameters(self, params) -> SetParametersResult:
        for param in params:
            reason = _param_error(param.name, param.value)
            if reason is not None:
                return SetParametersResult(successful=False, reason=reason)
        return SetParametersResult(successful=True)

    def _on_camera_info(self, msg: CameraInfo) -> None:
        fx = float(msg.k[0]) if len(msg.k) >= 1 else 0.0
        cx = float(msg.k[2]) if len(msg.k) >= 3 else 0.0
        if math.isfinite(fx) and fx > 0.0 and math.isfinite(cx):
            self._fx = fx
            self._cx = cx
            self._camera_info_width = int(msg.width)

    def _on_image(self, msg: CompressedImage) -> None:
        try:
            frame = decode_compressed_image(
                bytes(msg.data),
                processing_width=int(self.get_parameter('processing_width').value),
            )
        except (OSError, ValueError) as exc:
            self.get_logger().warning(f'Failed to decode compressed image: {exc}')
            return

        fx = self._fx
        cx = self._cx
        if self._camera_info_width > 0 and self._camera_info_width != frame.source_width:
            scale = frame.source_width / float(self._camera_info_width)
            fx *= scale
            cx *= scale

        config = self._current_config()
        roi_y_min = float(self.get_parameter('roi_y_min_ratio').value)
        roi_y_max = float(self.get_parameter('roi_y_max_ratio').value)
        detections = detect_colors(
            frame,
            config,
            roi_y_min_ratio=roi_y_min,
            roi_y_max_ratio=roi_y_max,
            fx=fx,
            cx=cx,
        )

        out = ColorDetectionArray()
        out.header = msg.header
        for det in detections:
            output = ColorDetection()
            output.color = det.color
            output.x_min = float(det.x_min)
            output.y_min = float(det.y_min)
            output.x_max = float(det.x_max)
            output.y_max = float(det.y_max)
            output.area = float(det.area)
            output.azimuth_rad = float(det.azimuth_rad)
            output.has_3d_point = False
            out.detections.append(output)
        self._detections_pub.publish(out)

        publish_debug = bool(self.get_parameter('publish_debug_image').value)
        has_debug_subscriber = self._debug_pub.get_subscription_count() > 0
        if not (publish_debug or has_debug_subscriber):
            return
        try:
            debug_data = render_debug_jpeg(
                frame,
                detections,
                roi_y_min_ratio=roi_y_min,
                roi_y_max_ratio=roi_y_max,
                jpeg_quality=int(self.get_parameter('jpeg_quality').value),
            )
        except (OSError, ValueError) as exc:
            self.get_logger().warning(f'Failed to encode debug image: {exc}')
            return

        debug_msg = CompressedImage()
        debug_msg.header = msg.header
        debug_msg.format = 'jpeg'
        debug_msg.data = debug_data
        self._debug_pub.publish(debug_msg)


def main(args: list[str] | None = None) -> None:
    """Entry point for the r550_hsv node."""
    rclpy.init(args=args)
    node = HsvNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
