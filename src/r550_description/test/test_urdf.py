"""Contract tests for r550_description URDF geometry, extrinsics, and launch."""

from __future__ import annotations

import math
import pathlib
import shutil
import subprocess
import time
import xml.etree.ElementTree as ET

import pytest


PKG_ROOT = pathlib.Path(__file__).resolve().parent.parent
URDF_PATH = PKG_ROOT / 'urdf' / 'r550.urdf'
LAUNCH_PATH = PKG_ROOT / 'launch' / 'description.launch.py'


def _parse_vec3(raw: str) -> tuple[float, float, float]:
    parts = [float(v) for v in raw.split()]
    assert len(parts) == 3, f'Expected 3 floats, got {raw!r}'
    return parts[0], parts[1], parts[2]


def _rot_x(a: float) -> list[list[float]]:
    c, s = math.cos(a), math.sin(a)
    return [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]


def _rot_y(a: float) -> list[list[float]]:
    c, s = math.cos(a), math.sin(a)
    return [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]


def _rot_z(a: float) -> list[list[float]]:
    c, s = math.cos(a), math.sin(a)
    return [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]


def _matmul(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    return [
        [sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)]
        for i in range(3)
    ]


def _rpy_matrix(rpy: tuple[float, float, float]) -> list[list[float]]:
    r, p, y = rpy
    return _matmul(_rot_z(y), _matmul(_rot_y(p), _rot_x(r)))


def _load_urdf_tree() -> tuple[ET.Element, dict[str, ET.Element], dict[str, ET.Element]]:
    assert URDF_PATH.is_file(), f'Missing URDF file: {URDF_PATH}'
    root = ET.parse(URDF_PATH).getroot()
    assert root.tag == 'robot'
    links = {el.attrib['name']: el for el in root.findall('link')}
    joints = {el.attrib['name']: el for el in root.findall('joint')}
    return root, links, joints


def test_urdf_links_and_root_base_link() -> None:
    _, links, joints = _load_urdf_tree()

    expected_links = {
        'base_link',
        'base_footprint',
        'laser_link',
        'laser',
        'imu_link',
        'camera_link',
        'camera_optical_frame',
        'rear_left_wheel_link',
        'rear_right_wheel_link',
        'front_left_wheel_link',
        'front_right_wheel_link',
    }
    assert expected_links.issubset(links.keys())

    children = {j.find('child').attrib['link'] for j in joints.values()}
    parents = {j.find('parent').attrib['link'] for j in joints.values()}
    root_links = parents - children
    assert root_links == {'base_link'}

    for name, joint in joints.items():
        assert joint.attrib['type'] == 'fixed', f'Joint {name} must be fixed for static TF tree'


def test_urdf_chassis_and_footprint_geometry() -> None:
    _, links, joints = _load_urdf_tree()

    fp_joint = joints['base_footprint_joint']
    assert fp_joint.find('parent').attrib['link'] == 'base_link'
    assert fp_joint.find('child').attrib['link'] == 'base_footprint'
    fp_xyz = _parse_vec3(fp_joint.find('origin').attrib['xyz'])
    fp_rpy = _parse_vec3(fp_joint.find('origin').attrib['rpy'])
    assert fp_xyz == pytest.approx((0.0, 0.0, -0.035), abs=1e-5)
    assert fp_rpy == pytest.approx((0.0, 0.0, 0.0), abs=1e-5)

    base_link = links['base_link']
    for tag in ('visual', 'collision'):
        elem = base_link.find(tag)
        assert elem is not None, f'base_link missing <{tag}>'
        box = elem.find('geometry/box')
        assert box is not None, f'base_link <{tag}> missing box geometry'
        size = _parse_vec3(box.attrib['size'])
        origin_xyz = _parse_vec3(elem.find('origin').attrib['xyz'])
        assert size == pytest.approx((0.271, 0.12, 0.06), abs=1e-4)
        assert origin_xyz == pytest.approx((0.1045, 0.0, 0.03), abs=1e-4)
        rear_x = origin_xyz[0] - size[0] / 2.0
        front_x = origin_xyz[0] + size[0] / 2.0
        assert rear_x == pytest.approx(-0.031, abs=1e-4)
        assert front_x == pytest.approx(0.240, abs=1e-4)


def test_urdf_wheelbase_track_width_and_wheel_dimensions() -> None:
    _, links, joints = _load_urdf_tree()

    wheel_specs = {
        'rear_left_wheel_joint': ('rear_left_wheel_link', 0.0, 0.081),
        'rear_right_wheel_joint': ('rear_right_wheel_link', 0.0, -0.081),
        'front_left_wheel_joint': ('front_left_wheel_link', 0.144, 0.081),
        'front_right_wheel_joint': ('front_right_wheel_link', 0.144, -0.081),
    }
    xs: dict[str, float] = {}
    ys: dict[str, float] = {}

    for jname, (child_link, exp_x, exp_y) in wheel_specs.items():
        joint = joints[jname]
        assert joint.find('parent').attrib['link'] == 'base_link'
        assert joint.find('child').attrib['link'] == child_link
        xyz = _parse_vec3(joint.find('origin').attrib['xyz'])
        assert xyz == pytest.approx((exp_x, exp_y, 0.0), abs=1e-4)
        xs[jname] = xyz[0]
        ys[jname] = xyz[1]

        cyl = links[child_link].find('visual/geometry/cylinder')
        assert cyl is not None, f'{child_link} missing cylinder visual'
        assert float(cyl.attrib['radius']) == pytest.approx(0.035, abs=1e-3)
        assert float(cyl.attrib['length']) == pytest.approx(0.028, abs=1e-4)

    wheelbase_left = xs['front_left_wheel_joint'] - xs['rear_left_wheel_joint']
    wheelbase_right = xs['front_right_wheel_joint'] - xs['rear_right_wheel_joint']
    track_rear = ys['rear_left_wheel_joint'] - ys['rear_right_wheel_joint']
    track_front = ys['front_left_wheel_joint'] - ys['front_right_wheel_joint']

    assert wheelbase_left == pytest.approx(0.144, abs=1e-4)
    assert wheelbase_right == pytest.approx(0.144, abs=1e-4)
    assert track_rear == pytest.approx(0.162, abs=1e-4)
    assert track_front == pytest.approx(0.162, abs=1e-4)


def test_urdf_lidar_and_imu_extrinsics() -> None:
    _, _, joints = _load_urdf_tree()

    laser_joint = joints['laser_joint']
    assert laser_joint.find('parent').attrib['link'] == 'base_link'
    assert laser_joint.find('child').attrib['link'] == 'laser_link'
    assert _parse_vec3(laser_joint.find('origin').attrib['xyz']) == pytest.approx(
        (0.13, 0.0, 0.115), abs=1e-4
    )
    assert _parse_vec3(laser_joint.find('origin').attrib['rpy']) == pytest.approx(
        (0.0, 0.0, 0.0), abs=1e-5
    )

    laser_alias = joints['laser_frame_joint']
    assert laser_alias.find('parent').attrib['link'] == 'laser_link'
    assert laser_alias.find('child').attrib['link'] == 'laser'
    assert _parse_vec3(laser_alias.find('origin').attrib['xyz']) == pytest.approx(
        (0.0, 0.0, 0.0), abs=1e-5
    )
    assert _parse_vec3(laser_alias.find('origin').attrib['rpy']) == pytest.approx(
        (0.0, 0.0, 0.0), abs=1e-5
    )

    imu_joint = joints['imu_joint']
    assert imu_joint.find('parent').attrib['link'] == 'base_link'
    assert imu_joint.find('child').attrib['link'] == 'imu_link'
    assert _parse_vec3(imu_joint.find('origin').attrib['xyz']) == pytest.approx(
        (0.0, 0.0, 0.0), abs=1e-5
    )
    assert _parse_vec3(imu_joint.find('origin').attrib['rpy']) == pytest.approx(
        (0.0, 0.0, 0.0), abs=1e-5
    )


def test_urdf_camera_extrinsics_and_optical_frame() -> None:
    _, _, joints = _load_urdf_tree()

    cam_joint = joints['camera_joint']
    assert cam_joint.find('parent').attrib['link'] == 'base_link'
    assert cam_joint.find('child').attrib['link'] == 'camera_link'
    cam_xyz = _parse_vec3(cam_joint.find('origin').attrib['xyz'])
    cam_rpy = _parse_vec3(cam_joint.find('origin').attrib['rpy'])

    # height_m = 0.1029 above floor -> 0.1029 - 0.035 = 0.0679 above rear-axle base_link
    assert cam_xyz == pytest.approx((0.20, 0.0, 0.0679), abs=1e-4)
    # roll_deg = -0.55 (right side tilted down => +0.55 deg REP-103 roll)
    # pitch_down_deg = -0.51 (-0.51 deg REP-103 pitch, tilted 0.51 deg up)
    # yaw_deg = +1.43 (+1.43 deg REP-103 yaw, turned left)
    assert cam_rpy == pytest.approx(
        (math.radians(0.55), math.radians(-0.51), math.radians(1.43)),
        abs=1e-5,
    )

    opt_joint = joints['camera_optical_joint']
    assert opt_joint.find('parent').attrib['link'] == 'camera_link'
    assert opt_joint.find('child').attrib['link'] == 'camera_optical_frame'
    opt_xyz = _parse_vec3(opt_joint.find('origin').attrib['xyz'])
    opt_rpy = _parse_vec3(opt_joint.find('origin').attrib['rpy'])
    assert opt_xyz == pytest.approx((0.0, 0.0, 0.0), abs=1e-5)
    assert opt_rpy == pytest.approx((-math.pi / 2.0, 0.0, -math.pi / 2.0), abs=1e-5)

    # Verify composed optical frame orientation in base_link:
    # +Z_optical points forward (+x), slightly left (+y), slightly up (+z)
    # +X_optical points right (-y), slightly down (-z)
    r_base_opt = _matmul(_rpy_matrix(cam_rpy), _rpy_matrix(opt_rpy))
    x_opt_in_base = (r_base_opt[0][0], r_base_opt[1][0], r_base_opt[2][0])
    z_opt_in_base = (r_base_opt[0][2], r_base_opt[1][2], r_base_opt[2][2])
    assert z_opt_in_base[0] > 0.99
    assert z_opt_in_base[1] == pytest.approx(math.sin(math.radians(1.43)), abs=1e-4)
    assert z_opt_in_base[2] == pytest.approx(math.sin(math.radians(0.51)), abs=1e-4)
    assert x_opt_in_base[1] < -0.99
    assert x_opt_in_base[2] == pytest.approx(math.sin(math.radians(-0.55)), abs=1e-4)


def test_check_urdf_validates_file() -> None:
    check_urdf = shutil.which('check_urdf')
    assert check_urdf is not None, 'check_urdf must be installed in ROS 2 environment'
    res = subprocess.run(
        [check_urdf, str(URDF_PATH)],
        capture_output=True,
        text=True,
        check=False,
    )
    assert res.returncode == 0, f'check_urdf failed:\n{res.stdout}\n{res.stderr}'
    assert 'root Link: base_link' in res.stdout


def test_description_launch_and_robot_state_publisher() -> None:
    assert LAUNCH_PATH.is_file(), f'Missing launch file: {LAUNCH_PATH}'

    # Verify launch file exposes use_sim_time argument via ros2 launch CLI
    args_res = subprocess.run(
        ['ros2', 'launch', str(LAUNCH_PATH), '--show-args'],
        capture_output=True,
        text=True,
        check=False,
    )
    assert args_res.returncode == 0, f'--show-args failed:\n{args_res.stdout}\n{args_res.stderr}'
    assert 'use_sim_time' in args_res.stdout

    # Launch robot_state_publisher via ros2 launch in an isolated ROS_DOMAIN_ID
    import os
    import signal

    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = '97'
    proc = subprocess.Popen(
        [
            'ros2', 'launch', 'r550_description', 'description.launch.py',
            'use_sim_time:=true',
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        env=env,
        start_new_session=True,
    )
    try:
        # Poll until /robot_state_publisher responds to parameter query
        deadline = time.monotonic() + 10.0
        sim_time_out = ''
        while time.monotonic() < deadline:
            assert proc.poll() is None, (
                f'ros2 launch exited early: {proc.stderr.read() if proc.stderr else ""}'
            )
            q = subprocess.run(
                ['ros2', 'param', 'get', '/robot_state_publisher', 'use_sim_time'],
                capture_output=True,
                text=True,
                env=env,
                check=False,
            )
            if q.returncode == 0:
                sim_time_out = q.stdout
                break
            time.sleep(0.3)

        assert 'Boolean value is: True' in sim_time_out, (
            f'Expected use_sim_time=True on /robot_state_publisher, got: {sim_time_out!r}'
        )

        # Verify /tf_static publishes all expected child frames from r550.urdf
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from tf2_msgs.msg import TFMessage

        rclpy.init(domain_id=97)
        try:
            node = Node('test_urdf_tf_listener')
            received: list[TFMessage] = []
            qos = QoSProfile(
                depth=10,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                reliability=ReliabilityPolicy.RELIABLE,
            )
            node.create_subscription(TFMessage, '/tf_static', received.append, qos)
            tf_deadline = time.monotonic() + 5.0
            frames: set[str] = set()
            while time.monotonic() < tf_deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                for msg in received:
                    for tf in msg.transforms:
                        frames.add(tf.header.frame_id)
                        frames.add(tf.child_frame_id)
                if 'camera_optical_frame' in frames and 'laser' in frames:
                    break
            node.destroy_node()
        finally:
            rclpy.shutdown()

        expected_frames = {
            'base_link',
            'base_footprint',
            'laser_link',
            'laser',
            'imu_link',
            'camera_link',
            'camera_optical_frame',
            'rear_left_wheel_link',
            'rear_right_wheel_link',
            'front_left_wheel_link',
            'front_right_wheel_link',
        }
        assert expected_frames.issubset(frames), f'Missing frames in /tf_static: {expected_frames - frames}'
    finally:
        try:
            os.killpg(proc.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        proc.wait(timeout=5)
