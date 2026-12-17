"""Bridge and normalize Gazebo Harmonic sensors/actuators onto real-car ROS 2 topics."""

from __future__ import annotations

import io
import math
import sys
import time

from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
import numpy as np
from PIL import Image as PilImage
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, CameraInfo, CompressedImage, Image, Imu, LaserScan
from tf2_ros import TransformBroadcaster


UNUSED_COVARIANCE = 1.0e6

REAL_HARDWARE_NODE_BASENAMES = frozenset({
    'r550_base',
    'r550_lidar',
    'usb_cam',
    'base_node',
    'feedback_node',
    'scan_node',
})

# Ref: docs/REFERENCE.md#HW-C70 (C70 calibrated intrinsics at 1280x720 baseline)
_C70_BASE_WIDTH = 1280.0
_C70_BASE_HEIGHT = 720.0
_C70_FX = 822.81496
_C70_FY = 819.18716
_C70_CX = 584.22601
_C70_CY = 400.34584


def find_conflicting_hardware_nodes(
    node_names_and_namespaces: list[tuple[str, str]],
) -> list[str]:
    """Return full ROS node names matching active real-car hardware drivers."""
    conflicts: list[str] = []
    for name, namespace in node_names_and_namespaces:
        clean_ns = namespace.rstrip('/')
        full_name = f'{clean_ns}/{name}' if clean_ns else f'/{name}'
        if name in REAL_HARDWARE_NODE_BASENAMES:
            conflicts.append(full_name)
    return sorted(set(conflicts))


def parse_mask_sectors_deg(raw: str) -> list[tuple[float, float]]:
    """Parse comma-separated inclusive degree sectors like '168:181,184:222'."""
    sectors: list[tuple[float, float]] = []
    for token in raw.split(','):
        item = token.strip()
        if not item:
            continue
        parts = item.split(':')
        if len(parts) != 2:
            raise ValueError(f'Invalid mask sector {item!r}, expected start:end')
        start = float(parts[0]) % 360.0
        end = float(parts[1]) % 360.0
        sectors.append((start, end))
    return sectors


def _angle_in_sectors(deg: float, sectors: list[tuple[float, float]]) -> bool:
    angle = deg % 360.0
    for start, end in sectors:
        if start <= end:
            if start <= angle <= end:
                return True
        else:
            if angle >= start or angle <= end:
                return True
    return False


def _build_camera_info(stamp, frame_id: str, width: int, height: int) -> CameraInfo:
    """Build CameraInfo scaled from C70 1280x720 calibration to simulated resolution."""
    sx = width / _C70_BASE_WIDTH
    sy = height / _C70_BASE_HEIGHT
    fx = _C70_FX * sx
    fy = _C70_FY * sy
    cx = _C70_CX * sx
    cy = _C70_CY * sy

    info = CameraInfo()
    info.header.stamp = stamp
    info.header.frame_id = frame_id
    info.width = width
    info.height = height
    info.distortion_model = 'plumb_bob'
    info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
    info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
    info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    return info


def _encode_jpeg(msg: Image, quality: int) -> bytes:
    """Encode a sensor_msgs/Image into JPEG bytes using Pillow and NumPy (no cv_bridge)."""
    raw = bytes(msg.data)
    enc = msg.encoding.lower()
    if enc == 'rgb8':
        arr = np.frombuffer(raw, dtype=np.uint8).reshape((msg.height, msg.width, 3))
        img = PilImage.fromarray(arr, mode='RGB')
    elif enc == 'bgr8':
        arr = np.frombuffer(raw, dtype=np.uint8).reshape((msg.height, msg.width, 3))[:, :, ::-1]
        img = PilImage.fromarray(arr, mode='RGB')
    elif enc == 'rgba8':
        arr = np.frombuffer(raw, dtype=np.uint8).reshape((msg.height, msg.width, 4))[:, :, :3]
        img = PilImage.fromarray(arr, mode='RGB')
    elif enc == 'bgra8':
        arr = np.frombuffer(raw, dtype=np.uint8).reshape((msg.height, msg.width, 4))[:, :, 2::-1]
        img = PilImage.fromarray(arr, mode='RGB')
    elif enc in ('mono8', '8uc1'):
        arr = np.frombuffer(raw, dtype=np.uint8).reshape((msg.height, msg.width))
        img = PilImage.fromarray(arr, mode='L').convert('RGB')
    else:
        raise ValueError(f'Unsupported image encoding {msg.encoding!r}')

    buf = io.BytesIO()
    img.save(buf, format='JPEG', quality=quality)
    return buf.getvalue()


class _StationaryGyroBias:
    """Lightweight ZUPT bias estimator for simulated IMU drift removal."""

    def __init__(
        self,
        *,
        enabled: bool,
        still_time: float,
        time_constant: float,
        max_rate: float,
    ) -> None:
        self.enabled = enabled
        self.still_time = still_time
        self.time_constant = time_constant
        self.max_rate = max_rate
        self.bias = [0.0, 0.0, 0.0]
        self._still_since: float | None = None
        self._last_t: float | None = None

    def update(
        self,
        t: float,
        vx: float,
        odom_wz: float,
        gx: float,
        gy: float,
        gz: float,
    ) -> tuple[float, float, float]:
        if not self.enabled:
            return gx, gy, gz
        still = abs(vx) < 0.005 and abs(odom_wz) < 0.01
        if not still:
            self._still_since = None
            self._last_t = t
            return gx - self.bias[0], gy - self.bias[1], gz - self.bias[2]

        if self._still_since is None:
            self._still_since = t
        dt = 0.0 if self._last_t is None else max(0.0, min(0.5, t - self._last_t))
        self._last_t = t

        if t - self._still_since >= self.still_time and dt > 0.0:
            raw = (gx, gy, gz)
            if all(abs(r - b) <= self.max_rate for r, b in zip(raw, self.bias)):
                alpha = dt / (self.time_constant + dt)
                self.bias = [b + alpha * (r - b) for b, r in zip(self.bias, raw)]

        return gx - self.bias[0], gy - self.bias[1], gz - self.bias[2]


class SimBridgeNode(Node):
    """Normalizes Gazebo /sim/* topics onto real-car topics and enforces hardware exclusion."""

    def __init__(self, **kwargs) -> None:
        super().__init__('r550_sim_bridge', **kwargs)

        self._hw_wait_sec = float(self.declare_parameter('hardware_check_wait_sec', 0.5).value)
        self._verify_no_real_hardware(wait_sec=self._hw_wait_sec)

        self._odom_frame = str(self.declare_parameter('odom_frame_id', 'odom').value)
        self._base_frame = str(self.declare_parameter('base_frame_id', 'base_link').value)
        self._imu_frame = str(self.declare_parameter('imu_frame_id', 'imu_link').value)
        self._laser_frame = str(self.declare_parameter('laser_frame_id', 'laser_link').value)
        self._camera_frame = str(
            self.declare_parameter('camera_frame_id', 'camera_optical_frame').value
        )

        self._publish_odom_tf = bool(self.declare_parameter('publish_odom_tf', False).value)
        self._odom_vx_scale = float(self.declare_parameter('odom_vx_scale', 1.0).value)
        self._gyro_scale = float(self.declare_parameter('gyro_scale', 1.0).value)

        self._cov_odom_xy = float(self.declare_parameter('odom_pose_covariance_xy', 0.01).value)
        self._cov_odom_yaw = float(self.declare_parameter('odom_pose_covariance_yaw', 0.05).value)
        self._cov_twist_vx = float(
            self.declare_parameter('odom_twist_covariance_vx', 0.001).value
        )
        self._cov_twist_wz = float(self.declare_parameter('odom_twist_covariance_wz', 0.01).value)
        self._cov_gyro = float(self.declare_parameter('imu_gyro_covariance', 1.0e-6).value)
        self._cov_accel = float(self.declare_parameter('imu_accel_covariance', 1.0e-4).value)

        zupt_enable = bool(self.declare_parameter('zupt_enable', True).value)
        zupt_still = float(self.declare_parameter('zupt_still_time', 1.0).value)
        zupt_tau = float(self.declare_parameter('zupt_time_constant', 5.0).value)
        zupt_max_rate = float(self.declare_parameter('zupt_max_rate', 0.01).value)
        self._zupt = _StationaryGyroBias(
            enabled=zupt_enable,
            still_time=zupt_still,
            time_constant=zupt_tau,
            max_rate=zupt_max_rate,
        )

        mask_raw = str(self.declare_parameter('mask_sectors_deg', '').value)
        self._mask_sectors = parse_mask_sectors_deg(mask_raw)
        self._battery_voltage = float(self.declare_parameter('sim_battery_voltage', 12.0).value)
        battery_rate_hz = float(self.declare_parameter('battery_rate_hz', 2.0).value)
        self._jpeg_quality = int(self.declare_parameter('jpeg_quality', 85).value)

        self._latest_vx = 0.0
        self._latest_wz = 0.0

        self._sim_cmd_pub = self.create_publisher(Twist, '/sim/cmd_vel', 10)
        self._odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self._imu_pub = self.create_publisher(Imu, '/imu/data', 10)
        self._imu_raw_pub = self.create_publisher(Imu, '/imu/data_raw', 10)
        self._scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self._cam_comp_pub = self.create_publisher(
            CompressedImage, '/camera/image/compressed', 10
        )
        self._cam_info_pub = self.create_publisher(
            CameraInfo, '/camera/camera_info', 10
        )
        self._battery_pub = self.create_publisher(BatteryState, '/battery', 10)
        self._tf_broadcaster = TransformBroadcaster(self) if self._publish_odom_tf else None

        self.create_subscription(Twist, '/cmd_vel_safe', self._on_cmd_vel_safe, 10)
        self.create_subscription(Odometry, '/sim/odom', self._on_odom, 10)
        self.create_subscription(Imu, '/sim/imu', self._on_imu, 10)
        self.create_subscription(
            LaserScan, '/sim/scan', self._on_scan, qos_profile_sensor_data
        )
        self.create_subscription(
            Image, '/sim/camera/image_raw', self._on_image, qos_profile_sensor_data
        )

        self.create_timer(1.0 / max(battery_rate_hz, 0.2), self._on_battery_timer)
        self.create_timer(1.0, self._on_hardware_watchdog)

        self.get_logger().info(
            'SimBridgeNode ready: /cmd_vel_safe -> /sim/cmd_vel, '
            'sensors normalized to /odom, /imu/data, /scan, /camera/image/compressed, /battery'
        )

    def _verify_no_real_hardware(self, *, wait_sec: float) -> None:
        executor = SingleThreadedExecutor(context=self.context)
        executor.add_node(self)
        try:
            deadline = time.monotonic() + max(0.0, wait_sec)
            while True:
                conflicts = find_conflicting_hardware_nodes(self.get_node_names_and_namespaces())
                if conflicts:
                    joined = ', '.join(conflicts)
                    raise RuntimeError(
                        f'Refusing simulation launch while real hardware nodes are active: {joined}'
                    )
                if time.monotonic() >= deadline:
                    break
                executor.spin_once(timeout_sec=0.05)
        finally:
            executor.remove_node(self)
            executor.shutdown()

    def _on_hardware_watchdog(self) -> None:
        conflicts = find_conflicting_hardware_nodes(self.get_node_names_and_namespaces())
        if conflicts:
            self._sim_cmd_pub.publish(Twist())
            joined = ', '.join(conflicts)
            self.get_logger().fatal(
                f'Real hardware node detected during simulation ({joined}); stopping vehicle'
            )
            raise RuntimeError(f'Real hardware node conflict detected: {joined}')

    def _on_cmd_vel_safe(self, msg: Twist) -> None:
        out = Twist()
        vx = float(msg.linear.x)
        wz = float(msg.angular.z)
        if math.isfinite(vx) and math.isfinite(wz):
            out.linear.x = vx
            out.angular.z = wz
        self._sim_cmd_pub.publish(out)

    def _on_odom(self, msg: Odometry) -> None:
        self._latest_vx = float(msg.twist.twist.linear.x)
        self._latest_wz = float(msg.twist.twist.angular.z)

        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self._odom_frame
        out.child_frame_id = self._base_frame
        out.pose = msg.pose
        out.twist = msg.twist
        out.twist.twist.linear.x *= self._odom_vx_scale

        pc = [0.0] * 36
        pc[0] = pc[7] = self._cov_odom_xy
        pc[14] = pc[21] = pc[28] = UNUSED_COVARIANCE
        pc[35] = self._cov_odom_yaw
        out.pose.covariance = pc

        tc = [0.0] * 36
        tc[0] = tc[7] = self._cov_twist_vx
        tc[14] = tc[21] = tc[28] = UNUSED_COVARIANCE
        tc[35] = self._cov_twist_wz
        out.twist.covariance = tc

        self._odom_pub.publish(out)
        if self._tf_broadcaster is not None:
            tf_msg = TransformStamped()
            tf_msg.header = out.header
            tf_msg.child_frame_id = out.child_frame_id
            tf_msg.transform.translation.x = out.pose.pose.position.x
            tf_msg.transform.translation.y = out.pose.pose.position.y
            tf_msg.transform.translation.z = out.pose.pose.position.z
            tf_msg.transform.rotation = out.pose.pose.orientation
            self._tf_broadcaster.sendTransform(tf_msg)

    def _on_imu(self, msg: Imu) -> None:
        raw = Imu()
        raw.header.stamp = msg.header.stamp
        raw.header.frame_id = self._imu_frame
        raw.orientation = msg.orientation
        raw.orientation_covariance = [-1.0] + [0.0] * 8
        g = self._cov_gyro
        a = self._cov_accel
        raw.angular_velocity_covariance = [g, 0.0, 0.0, 0.0, g, 0.0, 0.0, 0.0, g]
        raw.linear_acceleration_covariance = [a, 0.0, 0.0, 0.0, a, 0.0, 0.0, 0.0, a]
        raw.linear_acceleration = msg.linear_acceleration
        raw.angular_velocity.x = msg.angular_velocity.x
        raw.angular_velocity.y = msg.angular_velocity.y
        raw.angular_velocity.z = msg.angular_velocity.z * self._gyro_scale
        self._imu_raw_pub.publish(raw)

        t = raw.header.stamp.sec + raw.header.stamp.nanosec * 1e-9
        gx, gy, gz = self._zupt.update(
            t,
            self._latest_vx,
            self._latest_wz,
            raw.angular_velocity.x,
            raw.angular_velocity.y,
            raw.angular_velocity.z,
        )
        corr = Imu()
        corr.header = raw.header
        corr.orientation = raw.orientation
        corr.orientation_covariance = list(raw.orientation_covariance)
        corr.angular_velocity_covariance = list(raw.angular_velocity_covariance)
        corr.linear_acceleration_covariance = list(raw.linear_acceleration_covariance)
        corr.linear_acceleration = raw.linear_acceleration
        corr.angular_velocity.x = gx
        corr.angular_velocity.y = gy
        corr.angular_velocity.z = gz
        self._imu_pub.publish(corr)

    def _on_scan(self, msg: LaserScan) -> None:
        out = LaserScan()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self._laser_frame
        out.angle_min = msg.angle_min
        out.angle_max = msg.angle_max
        out.angle_increment = msg.angle_increment
        out.time_increment = msg.time_increment
        out.scan_time = msg.scan_time
        out.range_min = msg.range_min
        out.range_max = msg.range_max

        ranges = list(msg.ranges)
        intensities = list(msg.intensities) if msg.intensities else []
        if self._mask_sectors:
            for idx in range(len(ranges)):
                angle_deg = math.degrees(out.angle_min + idx * out.angle_increment)
                if _angle_in_sectors(angle_deg, self._mask_sectors):
                    ranges[idx] = float('inf')
                    if idx < len(intensities):
                        intensities[idx] = 0.0

        out.ranges = ranges
        out.intensities = intensities
        self._scan_pub.publish(out)

    def _on_image(self, msg: Image) -> None:
        jpeg_bytes = _encode_jpeg(msg, self._jpeg_quality)

        comp = CompressedImage()
        comp.header.stamp = msg.header.stamp
        comp.header.frame_id = self._camera_frame
        comp.format = 'jpeg'
        comp.data = jpeg_bytes
        self._cam_comp_pub.publish(comp)

        info = _build_camera_info(msg.header.stamp, self._camera_frame, msg.width, msg.height)
        self._cam_info_pub.publish(info)

    def _on_battery_timer(self) -> None:
        bat = BatteryState()
        bat.header.stamp = self.get_clock().now().to_msg()
        bat.voltage = float(self._battery_voltage)
        bat.percentage = 0.85
        bat.present = True
        bat.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        bat.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
        self._battery_pub.publish(bat)


def main(args: list[str] | None = None) -> int:
    rclpy.init(args=args)
    node: SimBridgeNode | None = None
    try:
        node = SimBridgeNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as exc:
        print(f'[r550_sim] {exc}', file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
