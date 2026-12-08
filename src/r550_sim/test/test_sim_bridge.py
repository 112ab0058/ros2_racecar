"""Contract and ROS graph seam tests for sim_bridge_node and config/bridge.yaml."""

from __future__ import annotations

import ast
import io
import math
import pathlib
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from PIL import Image as PilImage
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import BatteryState, CameraInfo, CompressedImage, Image, Imu, LaserScan
import yaml


PKG_ROOT = pathlib.Path(__file__).resolve().parent.parent
BRIDGE_YAML_PATH = PKG_ROOT / 'config' / 'bridge.yaml'
SRC_PY_ROOT = PKG_ROOT / 'r550_sim'

FORBIDDEN_IMPORT_PREFIXES = (
    'cv_bridge',
    'gradio',
    'r550_base',
    'r550_lidar',
    'r550_navigation',
    'r550_mission',
    'r550_web',
    'r550_vlm',
    'r550_bringup',
    'r550_description',
)


def _spin_until(executor: SingleThreadedExecutor, predicate, timeout_sec: float = 3.0) -> bool:
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.05)
        if predicate():
            return True
    return predicate()


def test_zero_cv_bridge_and_zero_cross_package_imports() -> None:
    py_files = list(SRC_PY_ROOT.rglob('*.py')) + list((PKG_ROOT / 'launch').glob('*.py'))
    assert py_files, 'Expected Python files in r550_sim'
    for py_file in py_files:
        tree = ast.parse(py_file.read_text(encoding='utf-8'), filename=str(py_file))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    root_mod = alias.name.split('.')[0]
                    assert root_mod not in FORBIDDEN_IMPORT_PREFIXES, (
                        f'Forbidden import {alias.name!r} in {py_file}'
                    )
            elif isinstance(node, ast.ImportFrom) and node.module:
                root_mod = node.module.split('.')[0]
                assert root_mod not in FORBIDDEN_IMPORT_PREFIXES, (
                    f'Forbidden import from {node.module!r} in {py_file}'
                )


def test_bridge_yaml_isolates_ground_truth_and_cmd_vel() -> None:
    assert BRIDGE_YAML_PATH.is_file(), f'Missing {BRIDGE_YAML_PATH}'
    entries = yaml.safe_load(BRIDGE_YAML_PATH.read_text(encoding='utf-8'))
    assert isinstance(entries, list)

    to_gz = [e['ros_topic_name'] for e in entries if e['direction'] == 'ROS_TO_GZ']
    assert to_gz == ['/sim/cmd_vel']

    by_topic = {e['ros_topic_name']: e for e in entries}
    assert by_topic['/sim/ground_truth']['direction'] == 'GZ_TO_ROS'
    assert by_topic['/sim/ground_truth']['ros_type_name'] == 'nav_msgs/msg/Odometry'
    assert by_topic['/clock']['direction'] == 'GZ_TO_ROS'
    assert by_topic['/sim/scan']['ros_type_name'] == 'sensor_msgs/msg/LaserScan'
    assert by_topic['/sim/imu']['ros_type_name'] == 'sensor_msgs/msg/Imu'
    assert by_topic['/sim/odom']['ros_type_name'] == 'nav_msgs/msg/Odometry'
    assert by_topic['/sim/camera/image_raw']['ros_type_name'] == 'sensor_msgs/msg/Image'


@pytest.mark.parametrize('conflicting_name', ['r550_base', 'r550_lidar', 'usb_cam'])
def test_sim_bridge_refuses_launch_when_real_hardware_node_active(conflicting_name: str) -> None:
    from r550_sim.sim_bridge_node import SimBridgeNode

    ctx = rclpy.Context()
    ctx.init(domain_id=98)
    blocker = Node(conflicting_name, context=ctx)
    exec_b = SingleThreadedExecutor(context=ctx)
    exec_b.add_node(blocker)
    # Give DDS a brief moment to register the node in the local context
    for _ in range(5):
        exec_b.spin_once(timeout_sec=0.05)

    try:
        with pytest.raises(RuntimeError, match=conflicting_name):
            SimBridgeNode(
                context=ctx,
                parameter_overrides=[
                    rclpy.parameter.Parameter('hardware_check_wait_sec', value=0.3),
                ],
            )
    finally:
        exec_b.remove_node(blocker)
        blocker.destroy_node()
        ctx.shutdown()


def test_sim_bridge_normalizes_sensors_masks_scan_and_forwards_cmd_vel_safe() -> None:
    from r550_sim.sim_bridge_node import SimBridgeNode

    ctx = rclpy.Context()
    ctx.init(domain_id=99)
    bridge = SimBridgeNode(
        context=ctx,
        parameter_overrides=[
            rclpy.parameter.Parameter('hardware_check_wait_sec', value=0.1),
            rclpy.parameter.Parameter('mask_sectors_deg', value='170:190'),
            rclpy.parameter.Parameter('sim_battery_voltage', value=12.0),
            rclpy.parameter.Parameter('battery_rate_hz', value=10.0),
            rclpy.parameter.Parameter('zupt_enable', value=False),
        ],
    )
    tester = Node('sim_bridge_test_harness', context=ctx)
    executor = SingleThreadedExecutor(context=ctx)
    executor.add_node(bridge)
    executor.add_node(tester)

    got_sim_cmd: list[Twist] = []
    got_odom: list[Odometry] = []
    got_imu: list[Imu] = []
    got_scan: list[LaserScan] = []
    got_compressed: list[CompressedImage] = []
    got_cam_info: list[CameraInfo] = []
    got_battery: list[BatteryState] = []

    tester.create_subscription(Twist, '/sim/cmd_vel', got_sim_cmd.append, 10)
    tester.create_subscription(Odometry, '/odom', got_odom.append, 10)
    tester.create_subscription(Imu, '/imu/data', got_imu.append, 10)
    tester.create_subscription(LaserScan, '/scan', got_scan.append, 10)
    tester.create_subscription(
        CompressedImage, '/camera/image/compressed', got_compressed.append, 10
    )
    tester.create_subscription(CameraInfo, '/camera/camera_info', got_cam_info.append, 10)
    tester.create_subscription(BatteryState, '/battery', got_battery.append, 10)

    pub_cmd = tester.create_publisher(Twist, '/cmd_vel_safe', 10)
    pub_odom = tester.create_publisher(Odometry, '/sim/odom', 10)
    pub_imu = tester.create_publisher(Imu, '/sim/imu', 10)
    pub_scan = tester.create_publisher(LaserScan, '/sim/scan', 10)
    pub_img = tester.create_publisher(Image, '/sim/camera/image_raw', 10)

    try:
        # Allow DDS pub/sub matching
        for _ in range(8):
            executor.spin_once(timeout_sec=0.05)

        # 1. /cmd_vel_safe -> /sim/cmd_vel (finite forwarded, non-finite zeroed)
        tw = Twist()
        tw.linear.x = 0.22
        tw.angular.z = -0.45
        pub_cmd.publish(tw)
        assert _spin_until(executor, lambda: len(got_sim_cmd) >= 1)
        assert got_sim_cmd[-1].linear.x == pytest.approx(0.22)
        assert got_sim_cmd[-1].angular.z == pytest.approx(-0.45)

        bad_tw = Twist()
        bad_tw.linear.x = float('nan')
        bad_tw.angular.z = float('inf')
        pub_cmd.publish(bad_tw)
        assert _spin_until(executor, lambda: len(got_sim_cmd) >= 2)
        assert got_sim_cmd[-1].linear.x == 0.0
        assert got_sim_cmd[-1].angular.z == 0.0

        # 2. /sim/odom -> /odom
        odom_msg = Odometry()
        odom_msg.header.frame_id = 'r550/odom'
        odom_msg.child_frame_id = 'r550/base_link'
        odom_msg.twist.twist.linear.x = 0.18
        pub_odom.publish(odom_msg)
        assert _spin_until(executor, lambda: len(got_odom) >= 1)
        assert got_odom[-1].header.frame_id == 'odom'
        assert got_odom[-1].child_frame_id == 'base_link'
        assert got_odom[-1].pose.covariance[0] == pytest.approx(0.01)

        # 3. /sim/imu -> /imu/data
        imu_msg = Imu()
        imu_msg.header.frame_id = 'gz_imu'
        imu_msg.angular_velocity.z = 0.25
        pub_imu.publish(imu_msg)
        assert _spin_until(executor, lambda: len(got_imu) >= 1)
        assert got_imu[-1].header.frame_id == 'imu_link'
        assert got_imu[-1].orientation_covariance[0] == -1.0
        assert got_imu[-1].angular_velocity.z == pytest.approx(0.25)

        # 4. /sim/scan (480 rays) -> /scan with 170:190 masked to inf
        scan_msg = LaserScan()
        scan_msg.header.frame_id = 'gz_lidar'
        scan_msg.angle_min = 0.0
        scan_msg.angle_increment = 2.0 * math.pi / 480.0
        scan_msg.angle_max = scan_msg.angle_increment * 479
        scan_msg.range_min = 0.1
        scan_msg.range_max = 12.0
        scan_msg.ranges = [1.5] * 480
        scan_msg.intensities = [42.0] * 480
        pub_scan.publish(scan_msg)
        assert _spin_until(executor, lambda: len(got_scan) >= 1)
        out_scan = got_scan[-1]
        assert out_scan.header.frame_id == 'laser_link'
        assert len(out_scan.ranges) == 480
        # Beam 0 (0 deg) unmasked; beam 240 (180 deg) masked to inf
        assert out_scan.ranges[0] == pytest.approx(1.5)
        assert math.isinf(out_scan.ranges[240])
        assert out_scan.intensities[240] == 0.0

        # 5. /sim/camera/image_raw -> Pillow JPEG /camera/image/compressed + /camera/camera_info
        raw_img = Image()
        raw_img.header.stamp.sec = 12
        raw_img.header.stamp.nanosec = 345
        raw_img.width = 640
        raw_img.height = 360
        raw_img.encoding = 'rgb8'
        raw_img.step = 640 * 3
        raw_img.data = bytes([200, 40, 60] * (640 * 360))
        pub_img.publish(raw_img)
        assert _spin_until(
            executor, lambda: len(got_compressed) >= 1 and len(got_cam_info) >= 1
        )
        comp = got_compressed[-1]
        assert comp.header.frame_id == 'camera_optical_frame'
        assert comp.format == 'jpeg'
        decoded = PilImage.open(io.BytesIO(bytes(comp.data)))
        assert decoded.size == (640, 360)

        info = got_cam_info[-1]
        assert info.header.frame_id == 'camera_optical_frame'
        assert info.width == 640
        assert info.height == 360
        assert info.k[0] == pytest.approx(822.81496 * 0.5, rel=1e-4)
        assert info.k[4] == pytest.approx(819.18716 * 0.5, rel=1e-4)

        # 6. /battery 12.0 V
        assert _spin_until(executor, lambda: len(got_battery) >= 1)
        assert got_battery[-1].voltage == pytest.approx(12.0)
        assert got_battery[-1].present is True
    finally:
        executor.remove_node(tester)
        executor.remove_node(bridge)
        tester.destroy_node()
        bridge.destroy_node()
        ctx.shutdown()
