"""Thin ROS 2 shell for L2 LiDAR-camera 3D target fusion (/r550_fusion)."""

from __future__ import annotations

import math
import threading

from geometry_msgs.msg import Point
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from r550_msgs.msg import ColorDetection, ColorDetectionArray

from r550_fusion.fusion_core import (
    DEFAULT_AZIMUTH_TOLERANCE_RAD,
    DEFAULT_CLUSTER_GAP_M,
    DEFAULT_FOREGROUND_MARGIN_M,
    DEFAULT_MAX_RANGE_M,
    DEFAULT_MIN_CLUSTER_POINTS,
    DEFAULT_MIN_RANGE_M,
    CameraIntrinsics,
    Detection2D,
    FusionConfig,
    LaserScanData,
    Transform3D,
    default_camera_from_laser_transform,
    fuse_detections,
)

# Ref: docs/REFERENCE.md#HW-N10P (N10P scans at 10 Hz / 0.1 s; 0.5 s = 5 missed scans timeout)
DEFAULT_SCAN_TIMEOUT_SEC = 0.5
# Ref: docs/REFERENCE.md#HW-GEOM (static/odom TF lookup timeout budget within 10 Hz fusion cycle)
DEFAULT_TF_TIMEOUT_SEC = 0.05


def _default_parameter_spec() -> dict[str, tuple[str, object]]:
    return {
        'detections_topic': ('string', '/hsv/detections'),
        'scan_topic': ('string', '/scan'),
        'camera_info_topic': ('string', '/camera/camera_info'),
        'targets_topic': ('string', '/perception/targets'),
        'map_frame': ('string', 'map'),
        'laser_frame': ('string', 'laser_link'),
        'camera_frame': ('string', 'camera_optical_frame'),
        'azimuth_tolerance_rad': ('double', DEFAULT_AZIMUTH_TOLERANCE_RAD),
        'cluster_gap_m': ('double', DEFAULT_CLUSTER_GAP_M),
        'min_range_m': ('double', DEFAULT_MIN_RANGE_M),
        'max_range_m': ('double', DEFAULT_MAX_RANGE_M),
        'foreground_margin_m': ('double', DEFAULT_FOREGROUND_MARGIN_M),
        'min_cluster_points': ('integer', DEFAULT_MIN_CLUSTER_POINTS),
        'scan_timeout_sec': ('double', DEFAULT_SCAN_TIMEOUT_SEC),
        'tf_timeout_sec': ('double', DEFAULT_TF_TIMEOUT_SEC),
    }


def _param_error(name: str, value: object) -> str | None:
    if name in (
        'detections_topic',
        'scan_topic',
        'camera_info_topic',
        'targets_topic',
        'map_frame',
        'laser_frame',
        'camera_frame',
    ):
        if not isinstance(value, str) or not value.strip():
            return f'{name} must be a non-empty string'
        return None
    if name == 'min_cluster_points':
        if isinstance(value, bool) or not isinstance(value, int) or value < 1:
            return f'{name} must be an integer >= 1'
        return None
    if name in (
        'azimuth_tolerance_rad',
        'cluster_gap_m',
        'min_range_m',
        'max_range_m',
        'foreground_margin_m',
        'scan_timeout_sec',
        'tf_timeout_sec',
    ):
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            return f'{name} must be a finite positive number'
        num = float(value)
        if not math.isfinite(num) or num <= 0.0:
            return f'{name} must be a finite positive number'
        return None
    return None


def _ros_transform_to_3d(tf_msg) -> Transform3D:
    t = tf_msg.transform.translation
    q = tf_msg.transform.rotation
    return Transform3D.from_quaternion_translation(
        qx=float(q.x),
        qy=float(q.y),
        qz=float(q.z),
        qw=float(q.w),
        tx=float(t.x),
        ty=float(t.y),
        tz=float(t.z),
    )


class FusionNode(Node):
    """Subscribe to 2D HSV detections + /scan + TF2 and publish 3D /perception/targets."""

    def __init__(self) -> None:
        super().__init__('r550_fusion')
        for name, (_, default) in _default_parameter_spec().items():
            self.declare_parameter(name, default)

        for name in _default_parameter_spec():
            err = _param_error(name, self.get_parameter(name).value)
            if err is not None:
                raise ValueError(err)

        self._lock = threading.Lock()
        self._config = self._build_config_from_params()
        self._map_frame = str(self.get_parameter('map_frame').value).strip()
        self._laser_frame = str(self.get_parameter('laser_frame').value).strip()
        self._camera_frame = str(self.get_parameter('camera_frame').value).strip()
        self._scan_timeout_sec = float(self.get_parameter('scan_timeout_sec').value)
        self._tf_timeout_sec = float(self.get_parameter('tf_timeout_sec').value)

        self._intrinsics = CameraIntrinsics()
        self._latest_scan: LaserScanData | None = None
        self._latest_scan_rx_ns: int = 0
        self._fallback_cam_from_laser = default_camera_from_laser_transform()

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        detections_topic = str(self.get_parameter('detections_topic').value).strip()
        scan_topic = str(self.get_parameter('scan_topic').value).strip()
        camera_info_topic = str(self.get_parameter('camera_info_topic').value).strip()
        targets_topic = str(self.get_parameter('targets_topic').value).strip()

        self._targets_pub = self.create_publisher(ColorDetectionArray, targets_topic, 10)
        self.create_subscription(LaserScan, scan_topic, self._on_scan, 10)
        self.create_subscription(CameraInfo, camera_info_topic, self._on_camera_info, 10)
        self.create_subscription(ColorDetectionArray, detections_topic, self._on_detections, 10)

        self.add_on_set_parameters_callback(self._on_set_parameters)
        self.get_logger().info(
            f'r550_fusion ready: {detections_topic} + {scan_topic} -> {targets_topic}'
        )

    def _build_config_from_params(self, overrides: dict[str, object] | None = None) -> FusionConfig:
        def _val(key: str) -> object:
            if overrides and key in overrides:
                return overrides[key]
            return self.get_parameter(key).value

        return FusionConfig(
            azimuth_tolerance_rad=float(_val('azimuth_tolerance_rad')),
            cluster_gap_m=float(_val('cluster_gap_m')),
            min_range_m=float(_val('min_range_m')),
            max_range_m=float(_val('max_range_m')),
            foreground_margin_m=float(_val('foreground_margin_m')),
            min_cluster_points=int(_val('min_cluster_points')),
        )

    def _on_set_parameters(self, params) -> SetParametersResult:
        updates: dict[str, object] = {}
        for param in params:
            err = _param_error(param.name, param.value)
            if err is not None:
                return SetParametersResult(successful=False, reason=err)
            updates[param.name] = param.value

        new_cfg = self._build_config_from_params(updates)
        if new_cfg.min_range_m >= new_cfg.max_range_m:
            return SetParametersResult(
                successful=False,
                reason='min_range_m must be strictly less than max_range_m',
            )

        with self._lock:
            self._config = new_cfg
            if 'map_frame' in updates:
                self._map_frame = str(updates['map_frame']).strip()
            if 'laser_frame' in updates:
                self._laser_frame = str(updates['laser_frame']).strip()
            if 'camera_frame' in updates:
                self._camera_frame = str(updates['camera_frame']).strip()
            if 'scan_timeout_sec' in updates:
                self._scan_timeout_sec = float(updates['scan_timeout_sec'])
            if 'tf_timeout_sec' in updates:
                self._tf_timeout_sec = float(updates['tf_timeout_sec'])
        return SetParametersResult(successful=True)

    def _on_camera_info(self, msg: CameraInfo) -> None:
        if len(msg.k) < 9 or msg.width <= 0 or msg.height <= 0:
            return
        candidate = CameraIntrinsics(
            fx=float(msg.k[0]),
            fy=float(msg.k[4]),
            cx=float(msg.k[2]),
            cy=float(msg.k[5]),
            width=int(msg.width),
            height=int(msg.height),
        )
        if candidate.is_valid():
            with self._lock:
                self._intrinsics = candidate

    def _on_scan(self, msg: LaserScan) -> None:
        scan_data = LaserScanData(
            angle_min=float(msg.angle_min),
            angle_increment=float(msg.angle_increment),
            range_min=float(msg.range_min),
            range_max=float(msg.range_max),
            ranges=tuple(float(r) for r in msg.ranges),
        )
        now_ns = self.get_clock().now().nanoseconds
        with self._lock:
            self._latest_scan = scan_data
            self._latest_scan_rx_ns = now_ns
            if msg.header.frame_id:
                self._laser_frame = msg.header.frame_id

    def _lookup_transform(
        self,
        target_frame: str,
        source_frame: str,
        stamp: Time,
        timeout_sec: float,
    ) -> Transform3D | None:
        timeout = Duration(seconds=timeout_sec)
        try:
            tf_msg = self._tf_buffer.lookup_transform(
                target_frame, source_frame, stamp, timeout=timeout
            )
            return _ros_transform_to_3d(tf_msg)
        except TransformException:
            # Fallback to latest available TF if exact stamp is slightly ahead of TF buffer.
            try:
                tf_msg = self._tf_buffer.lookup_transform(
                    target_frame, source_frame, Time(), timeout=Duration(seconds=0.0)
                )
                return _ros_transform_to_3d(tf_msg)
            except TransformException:
                return None

    def _on_detections(self, msg: ColorDetectionArray) -> None:
        now_ns = self.get_clock().now().nanoseconds
        with self._lock:
            config = self._config
            intrinsics = self._intrinsics
            map_frame = self._map_frame
            laser_frame = self._laser_frame
            camera_frame = self._camera_frame
            scan_timeout_ns = int(self._scan_timeout_sec * 1e9)
            tf_timeout_sec = self._tf_timeout_sec
            scan = (
                self._latest_scan
                if self._latest_scan is not None
                and (now_ns - self._latest_scan_rx_ns) <= scan_timeout_ns
                else None
            )

        detections_2d = [
            Detection2D(
                color=det.color,
                x_min=float(det.x_min),
                y_min=float(det.y_min),
                x_max=float(det.x_max),
                y_max=float(det.y_max),
                area=float(det.area),
                azimuth_rad=float(det.azimuth_rad),
            )
            for det in msg.detections
        ]

        stamp = Time.from_msg(msg.header.stamp)
        t_cam_from_laser = self._lookup_transform(
            camera_frame, laser_frame, stamp, tf_timeout_sec
        )
        if t_cam_from_laser is None:
            t_cam_from_laser = self._fallback_cam_from_laser

        t_map_from_laser = self._lookup_transform(
            map_frame, laser_frame, stamp, tf_timeout_sec
        )
        if t_map_from_laser is None and detections_2d:
            self.get_logger().warning(
                f'TF {map_frame} <- {laser_frame} unavailable; passing through 2D detections',
                throttle_duration_sec=5.0,
            )

        fused = fuse_detections(
            detections=detections_2d,
            scan=scan,
            intrinsics=intrinsics,
            t_cam_from_laser=t_cam_from_laser,
            t_map_from_laser=t_map_from_laser,
            config=config,
        )

        out_msg = ColorDetectionArray()
        out_msg.header.stamp = msg.header.stamp
        out_msg.header.frame_id = map_frame
        out_msg.detections = [
            ColorDetection(
                color=item.color,
                x_min=float(item.x_min),
                y_min=float(item.y_min),
                x_max=float(item.x_max),
                y_max=float(item.y_max),
                area=float(item.area),
                azimuth_rad=float(item.azimuth_rad),
                has_3d_point=bool(item.has_3d_point),
                map_point=Point(
                    x=float(item.map_point[0]),
                    y=float(item.map_point[1]),
                    z=float(item.map_point[2]),
                ),
            )
            for item in fused
        ]
        self._targets_pub.publish(out_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FusionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
