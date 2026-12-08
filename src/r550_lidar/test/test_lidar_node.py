"""Integration and contract tests for r550_lidar ROS 2 node, diagnostics, config, and schema."""

from __future__ import annotations

import ast
import math
import os
import pathlib
import pty
import signal
import subprocess
import threading
import time

from ament_index_python.packages import get_package_share_directory
from ament_index_python.resources import get_resource
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
import pytest
from rcl_interfaces.msg import Parameter as ParameterMsg, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

from r550_lidar.lidar_node import PARAMETERS, LidarNode
from r550_lidar.protocol import encode_packet
import yaml


def _revolution_bytes(dist_mm: int, override_beam0_mm: int | None = None) -> bytes:
    chunks = []
    for k in range(24):
        dists = [dist_mm] * 16
        if k == 0 and override_beam0_mm is not None:
            dists[0] = override_beam0_mm
        chunks.append(encode_packet(15.0 * k, 15.0 * k + 14.0, dists, intensity=75))
    return b''.join(chunks)


@pytest.fixture()
def ros_context():
    rclpy.init()
    try:
        yield
    finally:
        rclpy.try_shutdown()


def _spin_until(executor: SingleThreadedExecutor, predicate, timeout_s: float = 3.0) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.05)
        if predicate():
            return True
    return predicate()


def test_lidar_node_is_strictly_read_only():
    pkg_dir = pathlib.Path(__file__).resolve().parent.parent / 'r550_lidar'
    for py_file in sorted(pkg_dir.glob('*.py')):
        tree = ast.parse(py_file.read_text(encoding='utf-8'))
        for node in ast.walk(tree):
            if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute):
                assert node.func.attr not in ('write', 'writelines', 'send', 'send_break', 'create_subscription'), (
                    f'{py_file.name} must remain read-only; found call to .{node.func.attr}()'
                )


def test_lidar_node_streams_pty_to_scan_and_ok_diagnostics(ros_context):
    master_fd, slave_fd = pty.openpty()
    slave_path = os.ttyname(slave_fd)
    scans: list[LaserScan] = []
    diags: list[DiagnosticArray] = []

    stop_feed = threading.Event()
    feed_error: list[BaseException] = []

    def feed_pty():
        rev = _revolution_bytes(1536)  # 1.500 m after 0.036 m offset
        try:
            # Send partial first rev + 2 full revs + start of next rev
            os.write(master_fd, rev[10 * 108:])
            while not stop_feed.is_set():
                os.write(master_fd, rev)
                time.sleep(0.05)
        except OSError as exc:
            if not stop_feed.is_set():
                feed_error.append(exc)

    node = LidarNode(parameter_overrides=[('port', slave_path)])
    observer = Node('test_lidar_observer')
    observer.create_subscription(LaserScan, '/scan', scans.append, 10)
    observer.create_subscription(DiagnosticArray, '/diagnostics', diags.append, 10)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(observer)

    feeder = threading.Thread(target=feed_pty, daemon=True)
    feeder.start()
    try:
        assert _spin_until(executor, lambda: len(scans) >= 1 and any(
            d.status and d.status[0].level == DiagnosticStatus.OK for d in diags
        ), timeout_s=4.0)
        assert not feed_error
        scan = scans[-1]
        assert scan.header.frame_id == 'laser_link'
        assert len(scan.ranges) == 480
        assert len(scan.intensities) == 480
        # Beam 0 (0 deg) should be 1.536 - 0.036 = 1.500 m
        assert scan.ranges[0] == pytest.approx(1.500, abs=1e-3)
        # Beam 240 (180 deg) is inside default mask 168:181 -> inf
        assert math.isinf(scan.ranges[240])
        assert scan.intensities[240] == 0.0

        ok_diag = [d.status[0] for d in diags if d.status and d.status[0].level == DiagnosticStatus.OK][-1]
        kv = {item.key: item.value for item in ok_diag.values}
        assert kv['mode'] == 'READ ONLY'
        assert kv['interior_obstruction'] == 'false'
    finally:
        stop_feed.set()
        feeder.join(timeout=1.0)
        node.close()
        executor.remove_node(node)
        executor.remove_node(observer)
        node.destroy_node()
        observer.destroy_node()
        os.close(master_fd)
        os.close(slave_fd)


def _set_remote_param(executor: SingleThreadedExecutor, client, name: str, *,
                      string_value: str | None = None,
                      bool_value: bool | None = None) -> bool:
    val = ParameterValue()
    if string_value is not None:
        val.type = ParameterType.PARAMETER_STRING
        val.string_value = string_value
    elif bool_value is not None:
        val.type = ParameterType.PARAMETER_BOOL
        val.bool_value = bool_value
    req = SetParameters.Request(parameters=[ParameterMsg(name=name, value=val)])
    future = client.call_async(req)
    assert _spin_until(executor, future.done, timeout_s=2.0)
    return future.result().results[0].successful


def test_lidar_node_interior_obstruction_warning_and_live_param_update(ros_context):
    master_fd, slave_fd = pty.openpty()
    slave_path = os.ttyname(slave_fd)
    scans: list[LaserScan] = []
    diags: list[DiagnosticArray] = []
    stop_feed = threading.Event()

    def feed_pty():
        # Beam 0 at 141 mm - 36 mm = 0.105 m -> base_link x = 0.235 m (inside [-0.031, 0.240])
        rev_obstructed = _revolution_bytes(1536, override_beam0_mm=141)
        try:
            os.write(master_fd, rev_obstructed[10 * 108:])
            while not stop_feed.is_set():
                os.write(master_fd, rev_obstructed)
                time.sleep(0.05)
        except OSError:
            pass

    node = LidarNode(parameter_overrides=[('port', slave_path)])
    observer = Node('test_diag_observer')
    observer.create_subscription(DiagnosticArray, '/diagnostics', diags.append, 10)
    observer.create_subscription(LaserScan, '/scan', scans.append, 10)
    assert not node.has_parameter('echo2_topic')
    param_client = observer.create_client(SetParameters, '/r550_lidar/set_parameters')

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(observer)

    feeder = threading.Thread(target=feed_pty, daemon=True)
    feeder.start()
    try:
        assert param_client.wait_for_service(timeout_sec=2.0)
        assert _spin_until(
            executor,
            lambda: len(scans) >= 1 and any(
                d.status and d.status[0].level == DiagnosticStatus.WARN for d in diags
            ),
            timeout_s=4.0,
        )
        warn_diag = [d.status[0] for d in diags if d.status and d.status[0].level == DiagnosticStatus.WARN][-1]
        assert 'unmasked interior obstruction' in warn_diag.message
        kv = {item.key: item.value for item in warn_diag.values}
        assert kv['interior_obstruction'] == 'true'
        assert kv['interior_obstruction_count'] == '1'

        # Invalid mask rejected
        assert not _set_remote_param(executor, param_client, 'mask_sectors_deg', string_value='not_a_sector')

        # Masking 355:5 hides beam 0 -> diagnostics recovers to OK
        diags.clear()
        assert _set_remote_param(executor, param_client, 'mask_sectors_deg', string_value='355:5,168:181,184:222')
        assert _spin_until(
            executor,
            lambda: any(d.status and d.status[0].level == DiagnosticStatus.OK for d in diags),
            timeout_s=4.0,
        )

        # Unmask beam 0 again, then disable footprint check -> stays OK
        assert _set_remote_param(executor, param_client, 'footprint_check_enabled', bool_value=False)
        assert _set_remote_param(executor, param_client, 'mask_sectors_deg', string_value='168:181,184:222')
        diags.clear()
        assert _spin_until(
            executor,
            lambda: any(
                d.status and d.status[0].level == DiagnosticStatus.OK
                and any(kv.key == 'interior_obstruction' and kv.value == 'disabled' for kv in d.status[0].values)
                for d in diags
            ),
            timeout_s=4.0,
        )
    finally:
        stop_feed.set()
        feeder.join(timeout=1.0)
        node.close()
        executor.remove_node(node)
        executor.remove_node(observer)
        node.destroy_node()
        observer.destroy_node()
        os.close(master_fd)
        os.close(slave_fd)


def test_n10p_yaml_matches_node_parameter_defaults():
    pkg_root = pathlib.Path(__file__).resolve().parent.parent
    data = yaml.safe_load((pkg_root / 'config' / 'n10p.yaml').read_text(encoding='utf-8'))
    ros_params = data['r550_lidar']['ros__parameters']
    expected = {name: default for name, default, _ in PARAMETERS}
    assert set(ros_params) == set(expected)
    for key, default in expected.items():
        if isinstance(default, float):
            assert ros_params[key] == pytest.approx(default), key
        else:
            assert ros_params[key] == default, key


def test_settings_schema_manifest_and_launch_contract():
    pkg_root = pathlib.Path(__file__).resolve().parent.parent
    schema = yaml.safe_load((pkg_root / 'config' / 'settings_schema.yaml').read_text(encoding='utf-8'))
    assert schema['group_id'] == 'lidar'
    assert schema['node'] == '/r550_lidar'
    assert schema['title']
    param_names = {name for name, _, _ in PARAMETERS}
    fields = {f['name']: f for f in schema['fields']}
    assert {'range_offset_m', 'mask_sectors_deg', 'footprint_check_enabled', 'footprint_margin_m'} <= set(fields)
    for name, field in fields.items():
        assert name in param_names
        assert field['type'] in ('number', 'slider', 'boolean', 'select', 'text')
        assert field['label']

    # Verify launch file can be loaded cleanly (importable generate_launch_description)
    import importlib.util
    spec = importlib.util.spec_from_file_location(
        'lidar_launch', pkg_root / 'launch' / 'lidar.launch.py'
    )
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    assert callable(mod.generate_launch_description)


def test_ament_index_schema_and_ros2_launch_e2e():
    share_dir = pathlib.Path(get_package_share_directory('r550_lidar'))
    rel_path, prefix = get_resource('r550_settings_schema', 'r550_lidar')
    schema_path = pathlib.Path(prefix) / 'share' / 'r550_lidar' / rel_path.strip()
    assert schema_path.is_file()
    loaded = yaml.safe_load(schema_path.read_text(encoding='utf-8'))
    assert loaded['group_id'] == 'lidar'
    assert loaded['node'] == '/r550_lidar'

    launch_path = share_dir / 'launch' / 'lidar.launch.py'
    assert launch_path.is_file()
    args_res = subprocess.run(
        ['ros2', 'launch', str(launch_path), '--show-args'],
        capture_output=True,
        text=True,
        check=False,
    )
    assert args_res.returncode == 0, args_res.stderr
    assert '/dev/serial/by-id/usb-WCH.CN_USB_Single_Serial_0001-if00' in args_res.stdout

    master_fd, slave_fd = pty.openpty()
    slave_path = os.ttyname(slave_fd)
    stop_feed = threading.Event()

    def feed_pty():
        rev = _revolution_bytes(1536)
        try:
            os.write(master_fd, rev[10 * 108:])
            while not stop_feed.is_set():
                os.write(master_fd, rev)
                time.sleep(0.05)
        except OSError:
            pass

    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = '96'
    feeder = threading.Thread(target=feed_pty, daemon=True)
    feeder.start()
    proc = subprocess.Popen(
        ['ros2', 'launch', 'r550_lidar', 'lidar.launch.py', f'port:={slave_path}'],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        env=env,
        start_new_session=True,
    )
    try:
        rclpy.init(domain_id=96)
        try:
            observer = Node('test_launch_observer')
            scans: list[LaserScan] = []
            observer.create_subscription(LaserScan, '/scan', scans.append, 10)
            deadline = time.monotonic() + 8.0
            while time.monotonic() < deadline and not scans:
                assert proc.poll() is None, (
                    f'ros2 launch exited early: {proc.stderr.read() if proc.stderr else ""}'
                )
                rclpy.spin_once(observer, timeout_sec=0.1)
            observer.destroy_node()
            assert len(scans) >= 1
            assert len(scans[-1].ranges) == 480
        finally:
            rclpy.try_shutdown()
    finally:
        stop_feed.set()
        feeder.join(timeout=1.0)
        try:
            os.killpg(proc.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        proc.wait(timeout=5)
        os.close(master_fd)
        os.close(slave_fd)


