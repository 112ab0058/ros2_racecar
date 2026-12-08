"""Launch isolation static checks and headless Gazebo Harmonic smoke test."""

from __future__ import annotations

import ast
import importlib.util
import io
import math
import os
import pathlib
import signal
import subprocess
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from PIL import Image as PilImage
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import BatteryState, CameraInfo, CompressedImage, Imu, LaserScan
from tf2_msgs.msg import TFMessage


PKG_ROOT = pathlib.Path(__file__).resolve().parent.parent
REPO_ROOT = PKG_ROOT.parent.parent
LAUNCH_PATH = PKG_ROOT / 'launch' / 'sim.launch.py'
RUNTIME_PACKAGES_PATH = REPO_ROOT / 'tools' / 'runtime_packages.txt'


def test_runtime_packages_excludes_r550_sim() -> None:
    if not RUNTIME_PACKAGES_PATH.is_file():
        pytest.skip(f'Repo-level {RUNTIME_PACKAGES_PATH} not present in out-of-tree copy')
    pkgs = {
        line.strip()
        for line in RUNTIME_PACKAGES_PATH.read_text(encoding='utf-8').splitlines()
        if line.strip() and not line.strip().startswith('#')
    }
    assert 'r550_sim' not in pkgs


def test_launch_isolation_and_static_contracts() -> None:
    assert LAUNCH_PATH.is_file(), f'Missing {LAUNCH_PATH}'
    text = LAUNCH_PATH.read_text(encoding='utf-8')
    tree = ast.parse(text, filename=str(LAUNCH_PATH))

    # Zero cross-package Python imports and zero cv_bridge/gradio
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                assert not alias.name.startswith('r550_')
                assert alias.name.split('.')[0] not in ('cv_bridge', 'gradio')
        elif isinstance(node, ast.ImportFrom) and node.module:
            assert not node.module.startswith('r550_')
            assert node.module.split('.')[0] not in ('cv_bridge', 'gradio')

    # Never touches hardware serial/video devices or wires ground_truth into control/TF
    for forbidden in ('/dev/tty', '/dev/serial', '/dev/video', 'ground_truth'):
        assert forbidden not in text

    assert "DeclareLaunchArgument('headless', default_value='true')" in text
    assert "DeclareLaunchArgument('steer_p_gain', default_value='20.0')" in text
    assert "DeclareLaunchArgument('launch_safety_gate', default_value='true')" in text
    assert "'use_sim_time': True" in text


def test_sim_launch_show_args() -> None:
    res = subprocess.run(
        ['ros2', 'launch', 'r550_sim', 'sim.launch.py', '--show-args'],
        capture_output=True,
        text=True,
        check=False,
    )
    assert res.returncode == 0, f'--show-args failed:\n{res.stdout}\n{res.stderr}'
    for arg_name in ('headless', 'world', 'steer_p_gain', 'launch_safety_gate', 'publish_odom_tf'):
        assert arg_name in res.stdout


def test_headless_gazebo_smoke_topics_and_cmd_vel_safe() -> None:
    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = '96'

    proc = subprocess.Popen(
        [
            'ros2',
            'launch',
            'r550_sim',
            'sim.launch.py',
            'headless:=true',
            'launch_safety_gate:=false',
            'world:=track',
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        env=env,
        start_new_session=True,
    )

    ctx = rclpy.Context()
    ctx.init(domain_id=96)
    probe = Node('sim_smoke_probe', context=ctx)
    executor = SingleThreadedExecutor(context=ctx)
    executor.add_node(probe)

    clocks: list[Clock] = []
    odoms: list[Odometry] = []
    imus: list[Imu] = []
    scans: list[LaserScan] = []
    imgs: list[CompressedImage] = []
    infos: list[CameraInfo] = []
    batteries: list[BatteryState] = []
    truths: list[Odometry] = []
    tfs: list[TFMessage] = []

    probe.create_subscription(Clock, '/clock', clocks.append, 10)
    probe.create_subscription(Odometry, '/odom', odoms.append, 10)
    probe.create_subscription(Imu, '/imu/data', imus.append, 10)
    probe.create_subscription(LaserScan, '/scan', scans.append, 10)
    probe.create_subscription(CompressedImage, '/camera/image/compressed', imgs.append, 10)
    probe.create_subscription(CameraInfo, '/camera/camera_info', infos.append, 10)
    probe.create_subscription(BatteryState, '/battery', batteries.append, 10)
    probe.create_subscription(Odometry, '/sim/ground_truth', truths.append, 10)
    probe.create_subscription(TFMessage, '/tf', tfs.append, 10)

    cmd_pub = probe.create_publisher(Twist, '/cmd_vel_safe', 10)

    try:
        # 1. Wait for all live sensor topics from Gazebo + sim_bridge_node
        deadline = time.monotonic() + 25.0
        while time.monotonic() < deadline:
            if proc.poll() is not None:
                out = proc.stdout.read() if proc.stdout else ''
                pytest.fail(f'sim.launch.py exited prematurely ({proc.returncode}):\n{out}')
            executor.spin_once(timeout_sec=0.1)
            if (
                clocks
                and odoms
                and imus
                and scans
                and imgs
                and infos
                and batteries
                and truths
            ):
                break

        assert clocks, 'No /clock messages received from Gazebo'
        assert odoms, 'No /odom messages received'
        assert imus, 'No /imu/data messages received'
        assert scans, 'No /scan messages received'
        assert imgs, 'No /camera/image/compressed messages received'
        assert infos, 'No /camera/camera_info messages received'
        assert batteries, 'No /battery messages received'
        assert truths, 'No /sim/ground_truth messages received'

        assert odoms[-1].header.frame_id == 'odom'
        assert odoms[-1].child_frame_id == 'base_link'
        assert imus[-1].header.frame_id == 'imu_link'

        scan = scans[-1]
        assert scan.header.frame_id == 'laser_link'
        assert len(scan.ranges) == 480
        finite_ranges = [r for r in scan.ranges if math.isfinite(r)]
        assert len(finite_ranges) > 200, 'Expected lidar wall hits inside closed track'

        comp = imgs[-1]
        assert comp.format == 'jpeg'
        assert comp.header.frame_id == 'camera_optical_frame'
        decoded = PilImage.open(io.BytesIO(bytes(comp.data)))
        assert decoded.size == (640, 360)

        assert infos[-1].width == 640
        assert infos[-1].height == 360
        assert batteries[-1].voltage == pytest.approx(12.0, abs=1e-2)

        # Verify ground_truth is NEVER published on /tf
        for tf_msg in tfs:
            for tr in tf_msg.transforms:
                assert tr.header.frame_id != 'world'
                assert tr.child_frame_id != 'r550'

        # 2. Drive forward + left turn via /cmd_vel_safe and verify Ackermann motion
        start_x = truths[-1].pose.pose.position.x
        start_y = truths[-1].pose.pose.position.y
        start_odom_x = odoms[-1].pose.pose.position.x

        twist = Twist()
        twist.linear.x = 0.22
        twist.angular.z = 0.45

        drive_deadline = time.monotonic() + 2.5
        while time.monotonic() < drive_deadline:
            cmd_pub.publish(twist)
            executor.spin_once(timeout_sec=0.05)

        stop_twist = Twist()
        cmd_pub.publish(stop_twist)
        for _ in range(5):
            executor.spin_once(timeout_sec=0.05)

        end_x = truths[-1].pose.pose.position.x
        end_y = truths[-1].pose.pose.position.y
        end_odom_x = odoms[-1].pose.pose.position.x

        assert end_x - start_x > 0.08, (
            f'Vehicle did not move forward in ground_truth: start={start_x:.3f}, end={end_x:.3f}'
        )
        assert end_y - start_y > 0.005, (
            f'Vehicle did not steer left in ground_truth: start_y={start_y:.3f}, end_y={end_y:.3f}'
        )
        assert end_odom_x - start_odom_x > 0.08, (
            f'Odom did not advance: start={start_odom_x:.3f}, end={end_odom_x:.3f}'
        )
    finally:
        executor.remove_node(probe)
        probe.destroy_node()
        ctx.shutdown()
        try:
            os.killpg(proc.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        try:
            proc.wait(timeout=8)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            proc.wait(timeout=5)


def _load_sim_launch_module():
    spec = importlib.util.spec_from_file_location('r550_sim_launch', LAUNCH_PATH)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_has_gui_display_detection(tmp_path: pathlib.Path, monkeypatch: pytest.MonkeyPatch) -> None:
    mod = _load_sim_launch_module()

    # Empty env -> False
    assert mod.has_gui_display({}) is False

    # Missing X11 socket and missing Wayland socket -> False
    assert mod.has_gui_display({'DISPLAY': ':99'}) is False
    assert (
        mod.has_gui_display(
            {'WAYLAND_DISPLAY': 'wayland-99', 'XDG_RUNTIME_DIR': str(tmp_path)}
        )
        is False
    )

    # Valid X11 socket (with optional .screen suffix) -> True
    real_exists = pathlib.Path.exists

    def _fake_x11_exists(self: pathlib.Path) -> bool:
        if str(self) == '/tmp/.X11-unix/X0':
            return True
        return real_exists(self)

    monkeypatch.setattr(pathlib.Path, 'exists', _fake_x11_exists)
    assert mod.has_gui_display({'DISPLAY': ':0'}) is True
    assert mod.has_gui_display({'DISPLAY': ':0.1'}) is True
    assert mod.has_gui_display({'DISPLAY': ':99'}) is False

    # Remote DISPLAY host before ':' -> True
    assert mod.has_gui_display({'DISPLAY': '192.168.1.50:0'}) is True

    # Valid Wayland socket under XDG_RUNTIME_DIR -> True
    wayland_sock = tmp_path / 'wayland-0'
    wayland_sock.touch()
    assert (
        mod.has_gui_display(
            {'WAYLAND_DISPLAY': 'wayland-0', 'XDG_RUNTIME_DIR': str(tmp_path)}
        )
        is True
    )


def test_sim_actions_falls_back_to_headless_when_no_display(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo

    mod = _load_sim_launch_module()
    monkeypatch.delenv('DISPLAY', raising=False)
    monkeypatch.delenv('WAYLAND_DISPLAY', raising=False)
    monkeypatch.delenv('XDG_RUNTIME_DIR', raising=False)

    ld = mod.generate_launch_description()
    ctx = LaunchContext()
    for entity in ld.entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(ctx)
    ctx.launch_configurations['headless'] = 'false'

    actions = mod._sim_actions(ctx)
    log_msgs = [
        ''.join(part.perform(ctx) for part in a.msg)
        for a in actions
        if isinstance(a, LogInfo)
    ]
    assert any('--headless-rendering' in msg and '/tmp/.X11-unix' in msg for msg in log_msgs)

    def _eval(val) -> str:
        if isinstance(val, str):
            return val
        return ''.join(p.perform(ctx) if hasattr(p, 'perform') else str(p) for p in val)

    includes = [a for a in actions if isinstance(a, IncludeLaunchDescription)]
    assert len(includes) == 1
    gz_args_vals = [
        _eval(val)
        for key, val in includes[0].launch_arguments
        if _eval(key) == 'gz_args'
    ]
    assert len(gz_args_vals) == 1
    assert gz_args_vals[0].startswith('-r -s --headless-rendering ')

    # When a display socket IS available, headless:=false keeps GUI mode ('-r ')
    monkeypatch.setenv('DISPLAY', '192.168.1.50:0')
    gui_actions = mod._sim_actions(ctx)
    gui_includes = [a for a in gui_actions if isinstance(a, IncludeLaunchDescription)]
    assert len(gui_includes) == 1
    gui_gz_args = [
        _eval(val)
        for key, val in gui_includes[0].launch_arguments
        if _eval(key) == 'gz_args'
    ]
    assert len(gui_gz_args) == 1
    assert gui_gz_args[0].startswith('-r ')
    assert '--headless-rendering' not in gui_gz_args[0]

