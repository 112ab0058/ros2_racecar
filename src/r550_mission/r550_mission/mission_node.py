"""Thin ROS 2 node wrapper around MissionStateMachine and rolling corridor planner."""

from __future__ import annotations

import math
import sys
import threading

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid
import numpy as np
from r550_msgs.msg import ColorDetectionArray, MissionStatus, SafetyStatus
from r550_msgs.srv import ResetEstop, SetMissionMode
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.msg import SetParametersResult
from slam_toolbox.srv import Reset as SlamReset
from std_msgs.msg import Empty
import tf2_ros

from .rolling_goal import OccupancyGridSnapshot, Pose2D, RollingGoal
from .state_machine import (
    DEFAULT_CORNER_FORWARD_CLEARANCE_M,
    DEFAULT_CORNER_SHARP_TURN_RAD,
    DEFAULT_CORNER_SHORT_STALL_SEC,
    DEFAULT_MAX_CORNER_MANEUVERS,
    NAV_ABORTED,
    NAV_ACTIVE,
    NAV_CANCELED,
    NAV_IDLE,
    NAV_SUCCEEDED,
    DetectionItem,
    MissionStateMachine,
    SafetySnapshot,
)


def _yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _detections_from_msg(msg: ColorDetectionArray) -> tuple[DetectionItem, ...]:
    items = []
    for det in msg.detections:
        items.append(
            DetectionItem(
                color=det.color,
                area=float(det.area),
                azimuth_rad=float(det.azimuth_rad),
                has_3d_point=bool(det.has_3d_point),
                map_x=float(det.map_point.x),
                map_y=float(det.map_point.y),
            )
        )
    return tuple(items)


class MissionNode(Node):
    """ROS 2 Mission State Machine node (/r550_mission)."""

    def __init__(self, node_name: str = 'r550_mission', *, parameter_overrides=None) -> None:
        super().__init__(node_name, parameter_overrides=parameter_overrides)
        self._lock = threading.Lock()

        status_rate_hz = float(self.declare_parameter('status_rate_hz', 10.0).value)
        if status_rate_hz <= 0.0:
            raise ValueError('status_rate_hz must be > 0')

        target_laps = int(self.declare_parameter('target_laps', 2).value)
        direction = str(self.declare_parameter('direction', 'auto').value)
        lookahead_dist_m = float(self.declare_parameter('lookahead_dist_m', 0.70).value)
        wall_margin_m = float(self.declare_parameter('wall_margin_m', 0.20).value)
        visual_events_enabled = bool(self.declare_parameter('visual_events_enabled', False).value)
        goal_refresh_dist_m = float(self.declare_parameter('goal_refresh_dist_m', 0.45).value)
        goal_shift_threshold_m = float(self.declare_parameter('goal_shift_threshold_m', 0.25).value)
        goal_min_update_period_s = float(
            self.declare_parameter('goal_min_update_period_s', 0.35).value
        )
        start_gate_radius_m = float(self.declare_parameter('start_gate_radius_m', 0.40).value)
        start_exit_radius_m = float(self.declare_parameter('start_exit_radius_m', 0.50).value)
        min_lap_distance_m = float(self.declare_parameter('min_lap_distance_m', 2.4).value)
        min_lap_angle_rad = float(self.declare_parameter('min_lap_angle_rad', 4.5).value)
        finish_tolerance_m = float(self.declare_parameter('finish_tolerance_m', 0.15).value)
        visual_clear_timeout_s = float(self.declare_parameter('visual_clear_timeout_s', 1.2).value)
        visual_lateral_shift_m = float(self.declare_parameter('visual_lateral_shift_m', 0.13).value)
        min_visual_area = float(self.declare_parameter('min_visual_area', 0.0).value)
        nav_stall_timeout_sec = float(self.declare_parameter('nav_stall_timeout_sec', 8.0).value)
        max_consecutive_nav_aborts = int(
            self.declare_parameter('max_consecutive_nav_aborts', 8).value
        )
        if max_consecutive_nav_aborts < 1:
            raise ValueError('max_consecutive_nav_aborts must be >= 1')
        nav_abort_retry_delay_s = float(
            self.declare_parameter('nav_abort_retry_delay_s', 0.75).value
        )
        raw_max_corner = self.declare_parameter(
            'max_corner_maneuvers', DEFAULT_MAX_CORNER_MANEUVERS
        ).value
        # Why: Python bool is a subclass of int; reject booleans explicitly.
        if isinstance(raw_max_corner, bool) or int(raw_max_corner) < 1:
            raise ValueError('max_corner_maneuvers must be an integer >= 1')
        max_corner_maneuvers = int(raw_max_corner)
        corner_forward_clearance_m = float(
            self.declare_parameter(
                'corner_forward_clearance_m', DEFAULT_CORNER_FORWARD_CLEARANCE_M
            ).value
        )
        corner_sharp_turn_rad = float(
            self.declare_parameter('corner_sharp_turn_rad', DEFAULT_CORNER_SHARP_TURN_RAD).value
        )
        corner_short_stall_sec = float(
            self.declare_parameter('corner_short_stall_sec', DEFAULT_CORNER_SHORT_STALL_SEC).value
        )
        self._reset_timeout_sec = float(
            self.declare_parameter('reset_service_timeout_sec', 1.0).value
        )
        self._map_frame = str(self.declare_parameter('map_frame', 'map').value)
        self._base_frame = str(self.declare_parameter('base_frame', 'base_link').value)

        self.sm = MissionStateMachine(
            lookahead_dist_m=lookahead_dist_m,
            wall_margin_m=wall_margin_m,
            goal_refresh_dist_m=goal_refresh_dist_m,
            goal_shift_threshold_m=goal_shift_threshold_m,
            goal_min_update_period_s=goal_min_update_period_s,
            start_gate_radius_m=start_gate_radius_m,
            start_exit_radius_m=start_exit_radius_m,
            min_lap_distance_m=min_lap_distance_m,
            min_lap_angle_rad=min_lap_angle_rad,
            finish_tolerance_m=finish_tolerance_m,
            visual_clear_timeout_s=visual_clear_timeout_s,
            visual_lateral_shift_m=visual_lateral_shift_m,
            min_visual_area=min_visual_area,
            nav_stall_timeout_sec=nav_stall_timeout_sec,
            max_consecutive_nav_aborts=max_consecutive_nav_aborts,
            nav_abort_retry_delay_s=nav_abort_retry_delay_s,
            max_corner_maneuvers=max_corner_maneuvers,
            corner_forward_clearance_m=corner_forward_clearance_m,
            corner_sharp_turn_rad=corner_sharp_turn_rad,
            corner_short_stall_sec=corner_short_stall_sec,
        )
        self.sm.update_config(
            target_laps=target_laps,
            direction=direction,
            lookahead_dist_m=lookahead_dist_m,
            wall_margin_m=wall_margin_m,
            visual_events_enabled=visual_events_enabled,
        )

        self._grid: OccupancyGridSnapshot | None = None
        self._safety: SafetySnapshot | None = None
        self._fusion_detections: tuple[DetectionItem, ...] = ()
        self._fusion_det_time: float = -1e9
        self._hsv_detections: tuple[DetectionItem, ...] = ()
        self._hsv_det_time: float = -1e9

        self._nav_state = NAV_IDLE
        self._goal_handle = None
        self._goal_seq = 0
        self._pending_reset_futures: list = []
        self._reset_started_at: float | None = None

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        self._status_pub = self.create_publisher(MissionStatus, '/mission/status', 10)
        self._rolling_goal_pub = self.create_publisher(PoseStamped, '/mission/rolling_goal', 10)

        self.create_subscription(OccupancyGrid, '/map', self._on_map, 1)
        self.create_subscription(SafetyStatus, '/safety/status', self._on_safety, 10)
        self.create_subscription(
            ColorDetectionArray, '/perception/targets', self._on_fusion_detections, 10
        )
        self.create_subscription(
            ColorDetectionArray, '/hsv/detections', self._on_hsv_detections, 10
        )

        self.create_service(SetMissionMode, '/mission/set_mode', self._on_set_mode)
        self.create_service(ResetEstop, '/mission/reset_estop', self._on_reset_estop)

        self._nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self._slam_reset_cli = self.create_client(SlamReset, '/slam_toolbox/reset')
        self._global_clear_cli = self.create_client(
            ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap'
        )
        self._local_clear_cli = self.create_client(
            ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap'
        )

        self.add_on_set_parameters_callback(self._on_set_parameters)
        self._timer = self.create_timer(1.0 / status_rate_hz, self._tick)

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_map(self, msg: OccupancyGrid) -> None:
        if msg.info.width == 0 or msg.info.height == 0 or msg.info.resolution <= 0.0:
            return
        arr = np.asarray(msg.data, dtype=np.int8).reshape((msg.info.height, msg.info.width))
        snap = OccupancyGridSnapshot(
            width=int(msg.info.width),
            height=int(msg.info.height),
            resolution=float(msg.info.resolution),
            origin_x=float(msg.info.origin.position.x),
            origin_y=float(msg.info.origin.position.y),
            data=arr,
        )
        with self._lock:
            self._grid = snap

    def _on_safety(self, msg: SafetyStatus) -> None:
        snap = SafetySnapshot(
            mode=msg.mode,
            block_reason=msg.block_reason,
            authorized=bool(msg.authorized),
            estop_latched=bool(msg.estop_latched),
            low_voltage_tripped=bool(msg.low_voltage_tripped),
        )
        with self._lock:
            self._safety = snap

    def _on_fusion_detections(self, msg: ColorDetectionArray) -> None:
        items = _detections_from_msg(msg)
        now = self._now_sec()
        with self._lock:
            self._fusion_detections = items
            self._fusion_det_time = now

    def _on_hsv_detections(self, msg: ColorDetectionArray) -> None:
        items = _detections_from_msg(msg)
        now = self._now_sec()
        with self._lock:
            self._hsv_detections = items
            self._hsv_det_time = now

    def _on_set_mode(
        self, req: SetMissionMode.Request, resp: SetMissionMode.Response
    ) -> SetMissionMode.Response:
        with self._lock:
            ok, message = self.sm.set_mode(
                req.mode,
                target_laps=req.target_laps,
                direction=req.direction or None,
                visual_events_enabled=req.visual_events_enabled,
                safety=self._safety,
            )
            if ok and req.mode.strip().upper() == 'AUTONOMOUS':
                self._pending_reset_futures = []
                self._reset_started_at = None
                self._nav_state = NAV_IDLE
                self._goal_handle = None
                self._goal_seq += 1
        resp.success = ok
        resp.message = message
        return resp

    def _on_reset_estop(
        self, req: ResetEstop.Request, resp: ResetEstop.Response
    ) -> ResetEstop.Response:
        with self._lock:
            ok, message = self.sm.reset_estop(self._safety)
        if req.reason:
            message = f'{message} ({req.reason})'
        resp.success = ok
        resp.message = message
        return resp

    def _on_set_parameters(self, parameters: list[Parameter]) -> SetParametersResult:
        try:
            with self._lock:
                for p in parameters:
                    if p.name == 'target_laps':
                        self.sm.update_config(target_laps=int(p.value))
                    elif p.name == 'direction':
                        self.sm.update_config(direction=str(p.value))
                    elif p.name == 'lookahead_dist_m':
                        if float(p.value) <= 0.1:
                            return SetParametersResult(
                                successful=False, reason='lookahead_dist_m must be > 0.1'
                            )
                        self.sm.update_config(lookahead_dist_m=float(p.value))
                    elif p.name == 'wall_margin_m':
                        if float(p.value) < 0.05:
                            return SetParametersResult(
                                successful=False, reason='wall_margin_m must be >= 0.05'
                            )
                        self.sm.update_config(wall_margin_m=float(p.value))
                    elif p.name == 'visual_events_enabled':
                        self.sm.update_config(visual_events_enabled=bool(p.value))
                    elif p.name == 'max_consecutive_nav_aborts':
                        if int(p.value) < 1:
                            return SetParametersResult(
                                successful=False,
                                reason='max_consecutive_nav_aborts must be >= 1',
                            )
                        self.sm.update_config(max_consecutive_nav_aborts=int(p.value))
                    elif p.name == 'max_corner_maneuvers':
                        # Why: Python bool is a subclass of int; reject booleans explicitly.
                        if isinstance(p.value, bool) or int(p.value) < 1:
                            return SetParametersResult(
                                successful=False,
                                reason='max_corner_maneuvers must be an integer >= 1',
                            )
                        self.sm.update_config(max_corner_maneuvers=int(p.value))
        except Exception as exc:
            return SetParametersResult(successful=False, reason=str(exc))
        return SetParametersResult(successful=True)

    def _lookup_pose(self) -> Pose2D | None:
        try:
            tf = self._tf_buffer.lookup_transform(
                self._map_frame, self._base_frame, rclpy.time.Time()
            )
        except tf2_ros.TransformException:
            return None
        t = tf.transform.translation
        q = tf.transform.rotation
        yaw = _yaw_from_quaternion(q.x, q.y, q.z, q.w)
        return Pose2D(float(t.x), float(t.y), yaw)

    def _trigger_reset_and_clear(self, now: float) -> None:
        futures = []
        services = (
            ('/slam_toolbox/reset', self._slam_reset_cli, SlamReset.Request()),
            (
                '/global_costmap/clear_entirely_global_costmap',
                self._global_clear_cli,
                ClearEntireCostmap.Request(request=Empty()),
            ),
            (
                '/local_costmap/clear_entirely_local_costmap',
                self._local_clear_cli,
                ClearEntireCostmap.Request(request=Empty()),
            ),
        )
        for name, client, req in services:
            if client.service_is_ready():
                futures.append(client.call_async(req))
            else:
                self.get_logger().warning(
                    f'Optional reset/clear service {name} unavailable; skipping'
                )
        self._pending_reset_futures = futures
        self._reset_started_at = now

    def _is_reset_done(self, now: float) -> bool:
        if self._reset_started_at is None:
            return False
        if all(f.done() for f in self._pending_reset_futures):
            return True
        return (now - self._reset_started_at) >= self._reset_timeout_sec

    def _send_nav_goal(self, goal: RollingGoal) -> None:
        pose_msg = PoseStamped()
        pose_msg.header.stamp = self.get_clock().now().to_msg()
        pose_msg.header.frame_id = self._map_frame
        pose_msg.pose.position.x = float(goal.x)
        pose_msg.pose.position.y = float(goal.y)
        pose_msg.pose.orientation.z = math.sin(goal.yaw / 2.0)
        pose_msg.pose.orientation.w = math.cos(goal.yaw / 2.0)
        self._rolling_goal_pub.publish(pose_msg)

        if not self._nav_client.server_is_ready():
            with self._lock:
                if self._nav_state == NAV_ABORTED:
                    self._nav_state = NAV_IDLE
            self.get_logger().warning(
                '/navigate_to_pose action server not ready; deferring goal send',
                throttle_duration_sec=2.0,
            )
            return

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = pose_msg
        with self._lock:
            self._goal_seq += 1
            seq = self._goal_seq
            self._goal_handle = None
            self._nav_state = NAV_ACTIVE
        send_future = self._nav_client.send_goal_async(goal_msg)
        send_future.add_done_callback(lambda f, s=seq: self._on_goal_response(f, s))

    def _on_goal_response(self, future, seq: int) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:
            with self._lock:
                if seq == self._goal_seq:
                    self._nav_state = NAV_ABORTED
            self.get_logger().error(f'NavigateToPose send failed: {exc}')
            return

        if not goal_handle.accepted:
            with self._lock:
                if seq == self._goal_seq:
                    self._nav_state = NAV_ABORTED
            self.get_logger().warning('NavigateToPose goal rejected by server')
            return

        with self._lock:
            if seq != self._goal_seq:
                return
            self._goal_handle = goal_handle
        res_future = goal_handle.get_result_async()
        res_future.add_done_callback(lambda f, s=seq: self._on_goal_result(f, s))

    def _on_goal_result(self, future, seq: int) -> None:
        try:
            result = future.result()
            status = result.status
        except Exception:
            status = GoalStatus.STATUS_ABORTED

        with self._lock:
            if seq != self._goal_seq:
                return
            self._goal_handle = None
            if status == GoalStatus.STATUS_SUCCEEDED:
                self._nav_state = NAV_SUCCEEDED
            elif status == GoalStatus.STATUS_CANCELED:
                self._nav_state = NAV_CANCELED
            else:
                self._nav_state = NAV_ABORTED

    def _cancel_active_goal(self) -> None:
        with self._lock:
            handle = self._goal_handle
            self._goal_seq += 1
            self._goal_handle = None
            self._nav_state = NAV_IDLE
        if handle is not None:
            handle.cancel_goal_async()

    def _tick(self) -> None:
        now = self._now_sec()
        pose = self._lookup_pose()

        with self._lock:
            if (now - self._fusion_det_time) <= 0.6:
                detections = self._fusion_detections
            elif (now - self._hsv_det_time) <= 0.6:
                detections = self._hsv_detections
            else:
                detections = ()

            reset_done = self._is_reset_done(now)
            out = self.sm.step(
                now,
                grid=self._grid,
                pose=pose,
                safety=self._safety,
                detections=detections,
                nav_state=self._nav_state,
                reset_done=reset_done,
            )

        if out.request_reset_and_clear:
            self._trigger_reset_and_clear(now)

        if out.cancel_nav_goal:
            self._cancel_active_goal()
        elif out.goal_to_send is not None:
            self._send_nav_goal(out.goal_to_send)

        status_msg = MissionStatus()
        status_msg.stamp = self.get_clock().now().to_msg()
        status_msg.outer_mode = out.outer_mode
        status_msg.inner_state = out.inner_state
        status_msg.direction = out.direction
        status_msg.completed_laps = int(out.completed_laps)
        status_msg.target_laps = int(out.target_laps)
        status_msg.stop_reason = out.stop_reason
        status_msg.safety_authorized = bool(out.safety_authorized)
        status_msg.visual_events_enabled = bool(out.visual_events_enabled)
        self._status_pub.publish(status_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
