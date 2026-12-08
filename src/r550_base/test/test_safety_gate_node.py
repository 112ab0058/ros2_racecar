"""ROS-graph smoke tests for safety_gate_node, base_node (PTY serial), schema, and launch."""

from __future__ import annotations

import os
import pathlib
import pty
import select
import subprocess
import termios
import threading
import time

from ament_index_python.packages import get_package_share_directory
from ament_index_python.resources import get_resource
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import pytest
from r550_msgs.msg import SafetyHeartbeat, SafetyStatus
from r550_msgs.srv import ResetEstop
import rclpy
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import BatteryState, Imu
import yaml

from r550_base.protocol import bcc, decode_feedback, encode_command, stop_command
from r550_base.safety_gate import (
    BLOCK_ESTOP,
    BLOCK_NONE,
    MODE_AUTONOMOUS,
    MODE_ESTOP,
    MODE_TELEOP,
    SOURCE_TELEOP,
)

PKG_ROOT = pathlib.Path(__file__).resolve().parent.parent


def _spin_until(executor, predicate, timeout=4.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.05)
        if predicate():
            return True
    return False


def test_settings_schema_manifest_discovered_via_ament_index():
    share_dir = pathlib.Path(get_package_share_directory('r550_base'))
    rel_path, prefix = get_resource('r550_settings_schema', 'r550_base')
    schema_path = pathlib.Path(prefix) / 'share' / 'r550_base' / rel_path.strip()
    assert schema_path == share_dir / 'config' / 'settings_schema.yaml'
    assert (share_dir / 'settings_schema.yaml').is_file()
    assert schema_path.is_file(), f'Missing installed settings_schema.yaml at {schema_path}'
    schema = yaml.safe_load(schema_path.read_text(encoding='utf-8'))
    assert schema['group_id'] == 'base_safety'
    assert schema['node'] == '/r550_base'
    assert 'max_run_time' not in (PKG_ROOT / 'config' / 'r550_base.yaml').read_text(encoding='utf-8')
    names = {field['name'] for field in schema['fields']}
    expected = {
        'enable_commands',
        'max_vx',
        'max_reverse_vx',
        'max_wz',
        'max_accel',
        'min_steer_vx',
        'min_turn_radius_left',
        'min_turn_radius_right',
        'straight_trim',
        'min_battery_voltage',
        'battery_hysteresis',
    }
    assert expected.issubset(names)


def test_base_launch_exposes_sim_and_safety_args():
    launch_file = PKG_ROOT / 'launch' / 'base.launch.py'
    res = subprocess.run(
        ['ros2', 'launch', str(launch_file), '--show-args'],
        capture_output=True,
        text=True,
        check=False,
    )
    assert res.returncode == 0, res.stderr
    for arg in ('sim_mode', 'use_sim_time', 'port', 'enable_commands', 'publish_tf'):
        assert arg in res.stdout


def test_sim_mode_launch_starts_r550_base_and_supports_param_tuning():
    import signal

    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = '94'
    proc = subprocess.Popen(
        ['ros2', 'launch', 'r550_base', 'base.launch.py', 'sim_mode:=true'],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        env=env,
        start_new_session=True,
    )
    try:
        deadline = time.monotonic() + 8.0
        got_param = ''
        while time.monotonic() < deadline:
            assert proc.poll() is None, proc.stderr.read() if proc.stderr else ''
            q = subprocess.run(
                ['ros2', 'param', 'get', '/r550_base', 'min_turn_radius_left'],
                capture_output=True,
                text=True,
                env=env,
                check=False,
            )
            if q.returncode == 0:
                got_param = q.stdout
                break
            time.sleep(0.25)
        assert '0.315' in got_param, f'Unexpected min_turn_radius_left: {got_param!r}'

        s = subprocess.run(
            ['ros2', 'param', 'set', '/r550_base', 'max_vx', '0.25'],
            capture_output=True,
            text=True,
            env=env,
            check=False,
        )
        assert s.returncode == 0 and 'Set parameter successful' in s.stdout
    finally:
        try:
            os.killpg(proc.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        proc.wait(timeout=5)


def test_safety_gate_node_defaults_enable_commands_false():
    from r550_base.safety_gate_node import SafetyGateNode

    rclpy.init(domain_id=95)
    node = None
    try:
        node = SafetyGateNode()
        assert node.get_parameter('enable_commands').value is False
        assert node.gate.enable_commands is False
        assert not node.has_parameter('max_run_time')
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        rclpy.try_shutdown()


def test_safety_gate_node_ros_graph_arbitration_and_estop_reset():
    from rclpy.parameter import Parameter
    from r550_base.safety_gate_node import SafetyGateNode

    rclpy.init(domain_id=95)
    node = None
    client_node = None
    executor = None
    try:
        node = SafetyGateNode(
            parameter_overrides=[Parameter('enable_commands', Parameter.Type.BOOL, True)]
        )
        client_node = rclpy.create_node('test_safety_gate_client')
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.add_node(client_node)

        hb_pub = client_node.create_publisher(SafetyHeartbeat, '/safety/heartbeat', 10)
        teleop_pub = client_node.create_publisher(Twist, '/cmd_vel_teleop', 10)
        nav_pub = client_node.create_publisher(Twist, '/cmd_vel_nav', 10)
        odom_pub = client_node.create_publisher(Odometry, '/odom', 10)
        bat_pub = client_node.create_publisher(BatteryState, '/battery', 10)

        safe_msgs: list[Twist] = []
        status_msgs: list[SafetyStatus] = []
        client_node.create_subscription(Twist, '/cmd_vel_safe', safe_msgs.append, 10)
        client_node.create_subscription(SafetyStatus, '/safety/status', status_msgs.append, 10)
        reset_cli = client_node.create_client(ResetEstop, '/safety/reset_estop')
        assert reset_cli.wait_for_service(timeout_sec=2.0)

        def publish_inputs(mode, vx_teleop, wz_teleop, vx_nav=0.0):
            odom_pub.publish(Odometry())
            bat = BatteryState()
            bat.voltage = 12.1
            bat_pub.publish(bat)
            hb = SafetyHeartbeat()
            hb.mode = mode
            hb.strict_hold = mode == MODE_TELEOP
            hb.source = 'smoke_test'
            hb_pub.publish(hb)
            t_msg = Twist()
            t_msg.linear.x = vx_teleop
            t_msg.angular.z = wz_teleop
            teleop_pub.publish(t_msg)
            n_msg = Twist()
            n_msg.linear.x = vx_nav
            nav_pub.publish(n_msg)

        # Ramp up in TELEOP mode -> /cmd_vel_safe moves and /safety/status reports NONE
        for _ in range(8):
            publish_inputs(MODE_TELEOP, 0.2, 0.4, vx_nav=0.05)
            executor.spin_once(timeout_sec=0.05)
            time.sleep(0.03)

        assert _spin_until(
            executor,
            lambda: any(
                s.block_reason == BLOCK_NONE and s.active_source == SOURCE_TELEOP and s.cmd_vx > 0.01
                for s in status_msgs
            ),
        )
        assert any(m.linear.x > 0.01 and m.angular.z > 0.01 for m in safe_msgs)

        # Trigger ESTOP -> immediate zero & latched
        safe_msgs.clear()
        status_msgs.clear()
        publish_inputs(MODE_ESTOP, 0.2, 0.4)
        assert _spin_until(
            executor,
            lambda: any(s.estop_latched and s.block_reason == BLOCK_ESTOP for s in status_msgs),
        )
        assert safe_msgs[-1].linear.x == 0.0 and safe_msgs[-1].angular.z == 0.0

        # ResetEstop unlatches -> can authorize AUTONOMOUS
        req = ResetEstop.Request()
        req.reason = 'test clear'
        future = reset_cli.call_async(req)
        assert _spin_until(executor, future.done)
        assert future.result().success

        status_msgs.clear()
        for _ in range(5):
            publish_inputs(MODE_AUTONOMOUS, 0.2, 0.0, vx_nav=0.12)
            executor.spin_once(timeout_sec=0.05)
            time.sleep(0.03)
        assert _spin_until(
            executor,
            lambda: any(
                not s.estop_latched and s.mode == MODE_AUTONOMOUS and s.block_reason == BLOCK_NONE
                for s in status_msgs
            ),
        )
    finally:
        if executor is not None:
            executor.shutdown()
        if client_node is not None:
            client_node.destroy_node()
        if node is not None:
            node.close()
            node.destroy_node()
        rclpy.try_shutdown()


def test_base_node_pty_serial_rx_tx_and_stop_burst_on_exit():
    from r550_base.base_node import R550BaseNode

    master_fd, slave_fd = pty.openpty()
    attrs = termios.tcgetattr(slave_fd)
    attrs[3] &= ~termios.ECHO
    termios.tcsetattr(slave_fd, termios.TCSANOW, attrs)
    slave_path = os.ttyname(slave_fd)

    feedback_frame = bytes.fromhex(
        '7B 00 00 FA 00 00 FF 9C 00 00 00 00 40 00 00 00 00 00 0E AA 2F 44 6D 7D'
    )

    rclpy.init(domain_id=96)
    node = None
    client_node = None
    executor = None
    tx_bytes = bytearray()
    stop_reader = threading.Event()

    def _read_master():
        while not stop_reader.is_set():
            ready, _, _ = select.select([master_fd], [], [], 0.05)
            if ready:
                try:
                    chunk = os.read(master_fd, 4096)
                    if chunk:
                        tx_bytes.extend(chunk)
                except OSError:
                    break

    reader_thread = threading.Thread(target=_read_master, daemon=True)
    reader_thread.start()

    try:
        from rclpy.parameter import Parameter

        node = R550BaseNode(
            parameter_overrides=[
                Parameter('port', Parameter.Type.STRING, slave_path),
                Parameter('enable_commands', Parameter.Type.BOOL, True),
                Parameter('zupt_scan_topic', Parameter.Type.STRING, ''),
                Parameter('publish_tf', Parameter.Type.BOOL, False),
            ]
        )
        client_node = rclpy.create_node('test_base_node_client')
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.add_node(client_node)

        odoms: list[Odometry] = []
        imus: list[Imu] = []
        bats: list[BatteryState] = []
        client_node.create_subscription(Odometry, '/odom', odoms.append, 10)
        client_node.create_subscription(Imu, '/imu/data', imus.append, 10)
        client_node.create_subscription(BatteryState, '/battery', bats.append, 10)

        hb_pub = client_node.create_publisher(SafetyHeartbeat, '/safety/heartbeat', 10)
        teleop_pub = client_node.create_publisher(Twist, '/cmd_vel_teleop', 10)

        # Feed valid 24-byte STM32 feedback frames and send TELEOP command
        for _ in range(6):
            os.write(master_fd, feedback_frame)
            hb = SafetyHeartbeat()
            hb.mode = MODE_TELEOP
            hb.strict_hold = True
            hb_pub.publish(hb)
            cmd = Twist()
            cmd.linear.x = 0.2
            cmd.angular.z = 0.0
            teleop_pub.publish(cmd)
            executor.spin_once(timeout_sec=0.05)
            time.sleep(0.05)

        assert _spin_until(executor, lambda: len(odoms) >= 1 and len(imus) >= 1 and len(bats) >= 1)
        assert odoms[-1].twist.twist.linear.x == pytest.approx(0.25 * 1.035)
        assert bats[-1].voltage == pytest.approx(12.1)

        # Verify at least one valid 11-byte command frame was transmitted
        assert _spin_until(executor, lambda: len(tx_bytes) >= 11)
        assert tx_bytes[0] == 0x7B and tx_bytes[10] == 0x7D
        assert tx_bytes[1] == 0x00 and tx_bytes[2] == 0x00
        assert tx_bytes[9] == bcc(tx_bytes[:9])

        # Closing node must send stop_frames_on_exit (5) zero frames
        tx_bytes.clear()
        node.close()
        time.sleep(0.15)
        stop_frame = stop_command()
        assert tx_bytes.count(stop_frame) >= 5
    finally:
        stop_reader.set()
        reader_thread.join(timeout=1.0)
        if executor is not None:
            executor.shutdown()
        if client_node is not None:
            client_node.destroy_node()
        if node is not None:
            node.close()
            node.destroy_node()
        os.close(slave_fd)
        os.close(master_fd)
        rclpy.try_shutdown()
