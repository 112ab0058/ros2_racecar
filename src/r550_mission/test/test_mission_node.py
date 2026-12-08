"""ROS-graph integration tests for r550_mission node, schema, and launch."""

from __future__ import annotations

import math
import os
import pathlib
import signal
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid
import numpy as np
import pytest
from r550_msgs.msg import ColorDetection, ColorDetectionArray, MissionStatus, SafetyStatus
from r550_msgs.srv import ResetEstop, SetMissionMode
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from slam_toolbox.srv import Reset as SlamReset
from tf2_msgs.msg import TFMessage
import yaml

PKG_ROOT = pathlib.Path(__file__).resolve().parent.parent


def _spin_until(executor, predicate, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.05)
        if predicate():
            return True
    return False


def _make_ros_track_grid() -> OccupancyGrid:
    res = 0.02
    width = 100
    height = 100
    ox = -1.0
    oy = -1.0
    data = np.full((height, width), -1, dtype=np.int8)
    xs = ox + (np.arange(width) + 0.5) * res
    ys = oy + (np.arange(height) + 0.5) * res
    gx, gy = np.meshgrid(xs, ys)
    in_field = (np.abs(gx) <= 0.80) & (np.abs(gy) <= 0.80)
    in_island = (np.abs(gx) <= 0.20) & (np.abs(gy) <= 0.20)
    outer_wall = ((np.abs(gx) >= 0.80) & (np.abs(gx) <= 0.86) & (np.abs(gy) <= 0.86)) | (
        (np.abs(gy) >= 0.80) & (np.abs(gy) <= 0.86) & (np.abs(gx) <= 0.86)
    )
    island_wall = in_island & ((np.abs(gx) >= 0.16) | (np.abs(gy) >= 0.16))
    data[in_field & ~in_island] = 0
    data[outer_wall | island_wall] = 100

    msg = OccupancyGrid()
    msg.header.frame_id = 'map'
    msg.info.resolution = res
    msg.info.width = width
    msg.info.height = height
    msg.info.origin.position.x = ox
    msg.info.origin.position.y = oy
    msg.info.origin.orientation.w = 1.0
    msg.data = data.reshape(-1).tolist()
    return msg


def _make_tf(stamp, x: float, y: float, yaw: float) -> TFMessage:
    tf = TransformStamped()
    tf.header.stamp = stamp
    tf.header.frame_id = 'map'
    tf.child_frame_id = 'base_link'
    tf.transform.translation.x = float(x)
    tf.transform.translation.y = float(y)
    tf.transform.rotation.z = math.sin(yaw / 2.0)
    tf.transform.rotation.w = math.cos(yaw / 2.0)
    msg = TFMessage()
    msg.transforms.append(tf)
    return msg


def test_settings_schema_manifest_discovered_via_ament_index():
    share_dir = pathlib.Path(get_package_share_directory('r550_mission'))
    schema_path = share_dir / 'settings_schema.yaml'
    assert schema_path.is_file(), f'Missing installed settings_schema.yaml at {schema_path}'
    schema = yaml.safe_load(schema_path.read_text(encoding='utf-8'))
    assert schema['group_id'] == 'mission'
    assert schema['node'] == '/r550_mission'
    names = {field['name'] for field in schema['fields']}
    expected = {
        'target_laps',
        'direction',
        'lookahead_dist_m',
        'wall_margin_m',
        'visual_events_enabled',
    }
    assert expected.issubset(names)


def test_mission_launch_exposes_expected_args():
    launch_file = PKG_ROOT / 'launch' / 'mission.launch.py'
    res = subprocess.run(
        ['ros2', 'launch', str(launch_file), '--show-args'],
        capture_output=True,
        text=True,
        check=False,
    )
    assert res.returncode == 0, res.stderr
    for arg in (
        'use_sim_time',
        'target_laps',
        'direction',
        'lookahead_dist_m',
        'wall_margin_m',
        'visual_events_enabled',
    ):
        assert arg in res.stdout


def test_mission_node_ros_graph_goals_updates_and_estop_cancel():
    from r550_mission.mission_node import MissionNode

    rclpy.init(domain_id=96)
    mission_node = None
    helper = None
    action_server = None
    executor = None
    try:
        mission_node = MissionNode(
            parameter_overrides=[
                Parameter('status_rate_hz', Parameter.Type.DOUBLE, 20.0),
                Parameter('reset_service_timeout_sec', Parameter.Type.DOUBLE, 0.2),
            ]
        )
        helper = rclpy.create_node('test_mission_helper')
        executor = SingleThreadedExecutor()
        executor.add_node(mission_node)
        executor.add_node(helper)

        received_goals = []
        canceled_count = 0

        def on_goal(_goal_request):
            return GoalResponse.ACCEPT

        def on_cancel(_goal_handle):
            nonlocal canceled_count
            canceled_count += 1
            return CancelResponse.ACCEPT

        async def on_execute(goal_handle):
            received_goals.append(goal_handle.request.pose)
            deadline = time.monotonic() + 5.0
            while time.monotonic() < deadline and not goal_handle.is_cancel_requested:
                await rclpy.task.Future() if False else None
                time.sleep(0.02)
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
            else:
                goal_handle.succeed()
            return NavigateToPose.Result()

        # Use synchronous polling inside executor by keeping goal active until canceled or replaced
        active_handles = []

        def on_accept_handle(goal_handle):
            received_goals.append(goal_handle.request.pose)
            active_handles.append(goal_handle)

        action_server = ActionServer(
            helper,
            NavigateToPose,
            '/navigate_to_pose',
            execute_callback=lambda gh: NavigateToPose.Result(),
            goal_callback=on_goal,
            cancel_callback=on_cancel,
            handle_accepted_callback=on_accept_handle,
        )

        map_pub = helper.create_publisher(OccupancyGrid, '/map', 10)
        tf_pub = helper.create_publisher(TFMessage, '/tf', 10)
        safety_pub = helper.create_publisher(SafetyStatus, '/safety/status', 10)
        det_pub = helper.create_publisher(ColorDetectionArray, '/perception/targets', 10)

        statuses: list[MissionStatus] = []
        helper.create_subscription(MissionStatus, '/mission/status', statuses.append, 10)

        set_mode_cli = helper.create_client(SetMissionMode, '/mission/set_mode')
        reset_cli = helper.create_client(ResetEstop, '/mission/reset_estop')
        assert set_mode_cli.wait_for_service(timeout_sec=3.0)
        assert reset_cli.wait_for_service(timeout_sec=3.0)

        # Publish initial map, TF, and healthy safety
        grid_msg = _make_ros_track_grid()
        grid_msg.header.stamp = helper.get_clock().now().to_msg()
        map_pub.publish(grid_msg)
        tf_pub.publish(_make_tf(helper.get_clock().now().to_msg(), -0.50, -0.50, 0.0))

        safe_msg = SafetyStatus()
        safe_msg.mode = 'AUTONOMOUS'
        safe_msg.block_reason = 'NONE'
        safe_msg.authorized = True
        safety_pub.publish(safe_msg)

        assert _spin_until(executor, lambda: len(statuses) >= 1)
        assert statuses[-1].outer_mode == 'IDLE'

        # Start AUTONOMOUS via /mission/set_mode
        req = SetMissionMode.Request()
        req.mode = 'AUTONOMOUS'
        req.target_laps = 2
        req.direction = 'auto'
        req.visual_events_enabled = True
        fut = set_mode_cli.call_async(req)
        assert _spin_until(executor, fut.done)
        assert fut.result().success is True

        # Wait for CRUISE_LAP and first NavigateToPose goal
        assert _spin_until(
            executor,
            lambda: len(received_goals) >= 1 and statuses[-1].inner_state == 'CRUISE_LAP',
            timeout=5.0,
        )
        assert statuses[-1].direction == 'ccw'
        first_goal = received_goals[0]
        assert first_goal.pose.position.x > -0.20

        # Advance pose along south lane -> triggers rolling goal update around SE corner
        tf_pub.publish(_make_tf(helper.get_clock().now().to_msg(), 0.20, -0.50, 0.0))
        assert _spin_until(executor, lambda: len(received_goals) >= 2, timeout=5.0)
        assert received_goals[-1].pose.position.y > -0.40

        # Inject RED detection -> PASS_RED_RIGHT
        det_arr = ColorDetectionArray()
        det = ColorDetection()
        det.color = 'RED'
        det.area = 500.0
        det.has_3d_point = True
        det.map_point.x = 0.50
        det.map_point.y = 0.0
        det_arr.detections.append(det)
        det_pub.publish(det_arr)
        assert _spin_until(
            executor, lambda: statuses[-1].inner_state == 'PASS_RED_RIGHT', timeout=3.0
        )

        # Inject ESTOP via /safety/status -> latches ESTOP and cancels active Nav2 goal
        estop_msg = SafetyStatus()
        estop_msg.mode = 'ESTOP'
        estop_msg.block_reason = 'ESTOP'
        estop_msg.estop_latched = True
        safety_pub.publish(estop_msg)

        assert _spin_until(
            executor,
            lambda: statuses[-1].outer_mode == 'ESTOP' and canceled_count >= 1,
            timeout=4.0,
        )

        # Clear chassis safety and reset mission ESTOP
        safety_pub.publish(safe_msg)
        _spin_until(executor, lambda: False, timeout=0.15)
        r_req = ResetEstop.Request()
        r_req.reason = 'test clear'
        r_fut = reset_cli.call_async(r_req)
        assert _spin_until(executor, r_fut.done)
        assert r_fut.result().success is True
        assert _spin_until(executor, lambda: statuses[-1].outer_mode == 'IDLE', timeout=3.0)
    finally:
        if action_server is not None:
            action_server.destroy()
        if mission_node is not None:
            mission_node.destroy_node()
        if helper is not None:
            helper.destroy_node()
        if executor is not None:
            executor.shutdown()
        if rclpy.ok():
            rclpy.shutdown()


def test_mission_node_calls_slam_reset_and_costmap_clear_when_available():
    from r550_mission.mission_node import MissionNode

    rclpy.init(domain_id=97)
    mission_node = None
    helper = None
    executor = None
    try:
        mission_node = MissionNode(
            parameter_overrides=[
                Parameter('status_rate_hz', Parameter.Type.DOUBLE, 20.0),
                Parameter('reset_service_timeout_sec', Parameter.Type.DOUBLE, 1.0),
            ]
        )
        helper = rclpy.create_node('test_reset_services_helper')
        executor = SingleThreadedExecutor()
        executor.add_node(mission_node)
        executor.add_node(helper)

        called = {'slam': 0, 'global': 0, 'local': 0}

        def _on_slam(_req, resp):
            called['slam'] += 1
            return resp

        def _on_global(_req, resp):
            called['global'] += 1
            return resp

        def _on_local(_req, resp):
            called['local'] += 1
            return resp

        helper.create_service(SlamReset, '/slam_toolbox/reset', _on_slam)
        helper.create_service(
            ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap', _on_global
        )
        helper.create_service(
            ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap', _on_local
        )

        map_pub = helper.create_publisher(OccupancyGrid, '/map', 10)
        tf_pub = helper.create_publisher(TFMessage, '/tf', 10)
        statuses: list[MissionStatus] = []
        helper.create_subscription(MissionStatus, '/mission/status', statuses.append, 10)

        set_mode_cli = helper.create_client(SetMissionMode, '/mission/set_mode')
        assert set_mode_cli.wait_for_service(timeout_sec=3.0)

        grid_msg = _make_ros_track_grid()
        map_pub.publish(grid_msg)
        tf_pub.publish(_make_tf(helper.get_clock().now().to_msg(), -0.50, -0.50, 0.0))

        req = SetMissionMode.Request()
        req.mode = 'AUTONOMOUS'
        req.target_laps = 1
        req.direction = 'auto'
        req.visual_events_enabled = False
        fut = set_mode_cli.call_async(req)
        assert _spin_until(executor, fut.done)
        assert fut.result().success is True

        assert _spin_until(
            executor,
            lambda: (
                called['slam'] == 1
                and called['global'] == 1
                and called['local'] == 1
                and statuses
                and statuses[-1].inner_state == 'CRUISE_LAP'
            ),
            timeout=4.0,
        )
    finally:
        if mission_node is not None:
            mission_node.destroy_node()
        if helper is not None:
            helper.destroy_node()
        if executor is not None:
            executor.shutdown()
        if rclpy.ok():
            rclpy.shutdown()


def test_mission_launch_starts_node_and_supports_runtime_param_tuning():
    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = '98'
    proc = subprocess.Popen(
        ['ros2', 'launch', 'r550_mission', 'mission.launch.py', 'target_laps:=3'],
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
                ['ros2', 'param', 'get', '/r550_mission', 'target_laps'],
                capture_output=True,
                text=True,
                env=env,
                check=False,
            )
            if q.returncode == 0:
                got_param = q.stdout
                break
            time.sleep(0.25)
        assert '3' in got_param, f'Unexpected target_laps output: {got_param!r}'

        s = subprocess.run(
            ['ros2', 'param', 'set', '/r550_mission', 'lookahead_dist_m', '1.05'],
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


def test_mission_node_retries_transient_nav_abort_and_latches_after_max_consecutive():
    from r550_mission.mission_node import MissionNode

    rclpy.init(domain_id=99)
    mission_node = None
    helper = None
    action_server = None
    executor = None
    try:
        mission_node = MissionNode(
            parameter_overrides=[
                Parameter('status_rate_hz', Parameter.Type.DOUBLE, 20.0),
                Parameter('reset_service_timeout_sec', Parameter.Type.DOUBLE, 0.2),
                Parameter('max_consecutive_nav_aborts', Parameter.Type.INTEGER, 3),
                Parameter('nav_abort_retry_delay_s', Parameter.Type.DOUBLE, 0.0),
            ]
        )
        helper = rclpy.create_node('test_mission_abort_helper')
        executor = SingleThreadedExecutor()
        executor.add_node(mission_node)
        executor.add_node(helper)

        goal_count = 0
        abort_goals = True

        def on_execute(goal_handle):
            nonlocal goal_count
            goal_count += 1
            if abort_goals:
                goal_handle.abort()
            else:
                goal_handle.succeed()
            return NavigateToPose.Result()

        action_server = ActionServer(
            helper,
            NavigateToPose,
            '/navigate_to_pose',
            execute_callback=on_execute,
            goal_callback=lambda _req: GoalResponse.ACCEPT,
            cancel_callback=lambda _gh: CancelResponse.ACCEPT,
        )

        map_pub = helper.create_publisher(OccupancyGrid, '/map', 10)
        tf_pub = helper.create_publisher(TFMessage, '/tf', 10)
        safety_pub = helper.create_publisher(SafetyStatus, '/safety/status', 10)

        statuses: list[MissionStatus] = []
        helper.create_subscription(MissionStatus, '/mission/status', statuses.append, 10)

        set_mode_cli = helper.create_client(SetMissionMode, '/mission/set_mode')
        assert set_mode_cli.wait_for_service(timeout_sec=3.0)

        grid_msg = _make_ros_track_grid()
        grid_msg.header.stamp = helper.get_clock().now().to_msg()
        map_pub.publish(grid_msg)
        tf_pub.publish(_make_tf(helper.get_clock().now().to_msg(), -0.50, -0.50, 0.0))

        safe_msg = SafetyStatus()
        safe_msg.mode = 'AUTONOMOUS'
        safe_msg.block_reason = 'NONE'
        safe_msg.authorized = True
        safety_pub.publish(safe_msg)

        assert _spin_until(executor, lambda: len(statuses) >= 1)

        req = SetMissionMode.Request()
        req.mode = 'AUTONOMOUS'
        req.target_laps = 1
        req.direction = 'ccw'
        req.visual_events_enabled = False
        fut = set_mode_cli.call_async(req)
        assert _spin_until(executor, fut.done)
        assert fut.result().success is True

        assert mission_node.get_parameter('max_consecutive_nav_aborts').value == 3

        # Wait until 2 goals have aborted and a 3rd retry goal is dispatched, then let it succeed
        assert _spin_until(executor, lambda: goal_count >= 2, timeout=4.0)
        abort_goals = False
        assert _spin_until(executor, lambda: goal_count >= 3, timeout=4.0)
        assert statuses[-1].outer_mode == 'AUTONOMOUS'

        # Wait one tick so the 3rd goal's SUCCEEDED result is processed and abort counter resets
        _spin_until(executor, lambda: False, timeout=0.15)

        # Now force exactly 3 consecutive aborts -> must latch ESTOP with NAV_ABORT
        abort_goals = True
        start_count = goal_count
        assert _spin_until(
            executor,
            lambda: statuses[-1].outer_mode == 'ESTOP',
            timeout=5.0,
        )
        assert statuses[-1].stop_reason == 'NAV_ABORT'
        assert goal_count - start_count <= 3
    finally:
        if action_server is not None:
            action_server.destroy()
        if mission_node is not None:
            mission_node.destroy_node()
        if helper is not None:
            helper.destroy_node()
        if executor is not None:
            executor.shutdown()
        if rclpy.ok():
            rclpy.shutdown()


def test_mission_settings_schema_discovered_via_ament_index():
    from ament_index_python.resources import get_resource
    import yaml

    rel_path, prefix = get_resource('r550_settings_schema', 'r550_mission')
    schema_path = os.path.join(prefix, 'share', 'r550_mission', rel_path.strip())
    assert os.path.isfile(schema_path)
    with open(schema_path, encoding='utf-8') as fh:
        schema = yaml.safe_load(fh)
    assert schema['group_id'] == 'mission'
    assert schema['node'] == '/r550_mission'
