"""ROS 2 bridge, dual-mode safety heartbeat supervisor, and on-demand telemetry cache."""

from __future__ import annotations

import asyncio
import base64
from collections import deque
from collections.abc import Callable
import concurrent.futures
import logging
import math
import threading
import time
from typing import Any

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from r550_msgs.msg import MissionStatus, SafetyHeartbeat, SafetyStatus, VlmResult
from r550_msgs.srv import ResetEstop, SetMissionMode
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState, CompressedImage, LaserScan
from std_srvs.srv import Trigger
import tf2_ros

try:
    from diagnostic_msgs.msg import DiagnosticArray
except ImportError:  # pragma: no cover - allows pure-Python host tests without diagnostic_msgs
    DiagnosticArray = None

LOGGER = logging.getLogger(__name__)

FULL_RIGHT_RADIUS = 0.35
FULL_LEFT_RADIUS = 0.315
DEFAULT_TURN_RADIUS = 0.50
MIN_SPEED = 0.05
MAX_SPEED = 0.15
DEFAULT_SPEED = 0.10
DEFAULT_BACK_SPEED = 0.08

TELEOP_ACTIONS: dict[str, tuple[int, int, bool]] = {
    "straight": (1, 0, False),
    "left": (1, 1, False),
    "right": (1, -1, False),
    "full_left": (1, 1, True),
    "full_right": (1, -1, True),
    "back": (-1, 0, False),
    "back_left": (-1, 1, False),
    "back_right": (-1, -1, False),
}

DEFAULT_TELEOP_TIMEOUT_SEC = 0.28
DEFAULT_AUTO_TIMEOUT_SEC = 0.40


def _yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def compute_teleop_twist(
    action: str | None,
    *,
    speed: float = DEFAULT_SPEED,
    back_speed: float = DEFAULT_BACK_SPEED,
    turn_radius: float = DEFAULT_TURN_RADIUS,
) -> tuple[float, float]:
    """Compute Ackermann-safe `(vx, wz)` for a named teleop action."""
    if not action or action == "stop" or action not in TELEOP_ACTIONS:
        return 0.0, 0.0

    direction, steer, full = TELEOP_ACTIONS[action]
    clamped_speed = min(MAX_SPEED, max(MIN_SPEED, float(speed)))
    clamped_back = min(MAX_SPEED, max(MIN_SPEED, min(float(back_speed), clamped_speed)))
    vx = clamped_speed if direction > 0 else -clamped_back
    if steer == 0:
        return vx, 0.0

    if full:
        radius = FULL_LEFT_RADIUS if steer > 0 else FULL_RIGHT_RADIUS
    else:
        min_side = FULL_LEFT_RADIUS if steer > 0 else FULL_RIGHT_RADIUS
        radius = max(min_side, float(turn_radius))
    return vx, steer * vx / radius


class ControlSupervisor:
    """Thread-safe dual-mode safety heartbeat & dead-man switch state machine."""

    def __init__(
        self,
        *,
        teleop_timeout_sec: float = DEFAULT_TELEOP_TIMEOUT_SEC,
        auto_timeout_sec: float = DEFAULT_AUTO_TIMEOUT_SEC,
    ) -> None:
        self.teleop_timeout_sec = float(teleop_timeout_sec)
        self.auto_timeout_sec = float(auto_timeout_sec)
        self._lock = threading.Lock()
        self.mode: str = "IDLE"
        self.strict_hold: bool = True
        self.action: str = "stop"
        self.vx: float = 0.0
        self.wz: float = 0.0
        self.speed: float = DEFAULT_SPEED
        self.turn_radius: float = DEFAULT_TURN_RADIUS
        self.last_ping_at: float = 0.0
        self.last_hold_at: float = 0.0
        self.active_conn_id: int | None = None
        self.estop_reason: str = ""

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return {
                "mode": self.mode,
                "strict_hold": self.strict_hold,
                "action": self.action,
                "vx": round(self.vx, 4),
                "wz": round(self.wz, 4),
                "speed": round(self.speed, 3),
                "turn_radius": round(self.turn_radius, 3),
                "estop_reason": self.estop_reason,
                "connected": self.active_conn_id is not None,
            }

    def on_connect(self, conn_id: int, now: float) -> None:
        with self._lock:
            self.active_conn_id = conn_id
            if self.mode == "AUTONOMOUS":
                self.last_ping_at = now

    def on_teleop(
        self,
        conn_id: int,
        action: str | None,
        now: float,
        *,
        speed: float | None = None,
        turn_radius: float | None = None,
        vx: float | None = None,
        wz: float | None = None,
    ) -> dict[str, Any]:
        with self._lock:
            self.active_conn_id = conn_id
            if speed is not None and math.isfinite(float(speed)):
                self.speed = min(MAX_SPEED, max(MIN_SPEED, float(speed)))
            if turn_radius is not None and math.isfinite(float(turn_radius)):
                self.turn_radius = max(FULL_LEFT_RADIUS, float(turn_radius))

            if self.mode == "ESTOP":
                self.action = "stop"
                self.vx = 0.0
                self.wz = 0.0
                return self._locked_decision()

            if action is None and (vx is not None or wz is not None):
                vx_f = float(vx) if vx is not None else 0.0
                wz_f = float(wz) if wz is not None else 0.0
                if (
                    not (math.isfinite(vx_f) and math.isfinite(wz_f))
                    or (abs(vx_f) < 1e-6 and abs(wz_f) < 1e-6)
                ):
                    if self.mode == "TELEOP":
                        self.mode = "IDLE"
                    self.action = "stop"
                    self.vx = 0.0
                    self.wz = 0.0
                    return self._locked_decision()
                clamped_vx = max(-MAX_SPEED, min(MAX_SPEED, vx_f))
                self.mode = "TELEOP"
                self.strict_hold = True
                self.action = "manual"
                self.vx = clamped_vx
                self.wz = wz_f
                self.last_hold_at = now
                return self._locked_decision()

            if not action or action == "stop" or action not in TELEOP_ACTIONS:
                if self.mode == "TELEOP":
                    self.mode = "IDLE"
                self.action = "stop"
                self.vx = 0.0
                self.wz = 0.0
                return self._locked_decision()

            comp_vx, comp_wz = compute_teleop_twist(
                action,
                speed=self.speed,
                turn_radius=self.turn_radius,
            )
            self.mode = "TELEOP"
            self.strict_hold = True
            self.action = action
            self.vx = comp_vx
            self.wz = comp_wz
            self.last_hold_at = now
            return self._locked_decision()

    def on_heartbeat(
        self,
        conn_id: int,
        now: float,
        *,
        strict_hold: bool | None = None,
        holding: bool | None = None,
    ) -> dict[str, Any]:
        with self._lock:
            self.active_conn_id = conn_id
            if strict_hold is not None and self.mode == "AUTONOMOUS":
                self.strict_hold = bool(strict_hold)
            if self.mode == "AUTONOMOUS" and not self.strict_hold:
                self.last_ping_at = now
            if holding is True:
                self.last_hold_at = now
            return self._locked_decision()

    def on_ping(self, conn_id: int, now: float) -> dict[str, Any]:
        with self._lock:
            self.active_conn_id = conn_id
            if self.mode == "AUTONOMOUS" and not self.strict_hold:
                self.last_ping_at = now
            return self._locked_decision()

    def on_stop(self, conn_id: int) -> dict[str, Any]:
        with self._lock:
            self.active_conn_id = conn_id
            if self.mode == "TELEOP":
                self.mode = "IDLE"
            self.strict_hold = True
            self.action = "stop"
            self.vx = 0.0
            self.wz = 0.0
            return self._locked_decision()

    def arm_autonomous(self, now: float, *, strict_hold: bool = False) -> tuple[bool, str]:
        with self._lock:
            if self.mode == "ESTOP":
                return False, f"ESTOP latched ({self.estop_reason or 'reset required'})"
            self.mode = "AUTONOMOUS"
            self.strict_hold = bool(strict_hold)
            self.action = "auto"
            self.vx = 0.0
            self.wz = 0.0
            self.last_ping_at = now
            self.last_hold_at = now
            return True, "AUTONOMOUS armed"

    def disarm_to_idle(self) -> dict[str, Any]:
        with self._lock:
            if self.mode != "ESTOP":
                self.mode = "IDLE"
            self.strict_hold = True
            self.action = "stop"
            self.vx = 0.0
            self.wz = 0.0
            return self._locked_decision()

    def trigger_estop(self, reason: str = "web_estop") -> dict[str, Any]:
        with self._lock:
            self.mode = "ESTOP"
            self.strict_hold = True
            self.action = "stop"
            self.vx = 0.0
            self.wz = 0.0
            self.estop_reason = reason
            return self._locked_decision()

    def reset_estop(self) -> dict[str, Any]:
        with self._lock:
            self.mode = "IDLE"
            self.strict_hold = True
            self.action = "stop"
            self.vx = 0.0
            self.wz = 0.0
            self.estop_reason = ""
            return self._locked_decision()

    def on_disconnect(self, conn_id: int) -> tuple[str | None, dict[str, Any]]:
        with self._lock:
            if self.active_conn_id != conn_id:
                return None, self._locked_decision()
            self.active_conn_id = None
            if self.mode == "TELEOP":
                self.mode = "IDLE"
                self.strict_hold = True
                self.action = "stop"
                self.vx = 0.0
                self.wz = 0.0
                return "teleop_disconnect", self._locked_decision()
            if self.mode == "AUTONOMOUS":
                self.mode = "ESTOP"
                self.strict_hold = True
                self.action = "stop"
                self.vx = 0.0
                self.wz = 0.0
                self.estop_reason = "ws_disconnect"
                return "autonomous_disconnect", self._locked_decision()
            return None, self._locked_decision()

    def step(self, now: float) -> tuple[str | None, dict[str, Any]]:
        with self._lock:
            event: str | None = None
            if self.mode == "TELEOP" and (now - self.last_hold_at) > self.teleop_timeout_sec:
                self.mode = "IDLE"
                self.strict_hold = True
                self.action = "stop"
                self.vx = 0.0
                self.wz = 0.0
                event = "teleop_timeout"
            elif self.mode == "AUTONOMOUS":
                last_at = self.last_hold_at if self.strict_hold else self.last_ping_at
                timeout = (
                    self.teleop_timeout_sec if self.strict_hold else self.auto_timeout_sec
                )
                if (now - last_at) > timeout:
                    self.mode = "ESTOP"
                    self.strict_hold = True
                    self.action = "stop"
                    self.vx = 0.0
                    self.wz = 0.0
                    self.estop_reason = "ws_heartbeat_timeout"
                    event = "autonomous_timeout"
            return event, self._locked_decision()

    def _locked_decision(self) -> dict[str, Any]:
        return {
            "mode": self.mode,
            "strict_hold": self.strict_hold,
            "action": self.action,
            "vx": self.vx,
            "wz": self.wz,
            "estop_reason": self.estop_reason,
        }


class RosBridge:
    """Thread-safe ROS 2 bridge backing REST and WebSocket endpoints."""

    def __init__(
        self,
        *,
        node_name: str = "r550_web_console",
        teleop_timeout_sec: float = DEFAULT_TELEOP_TIMEOUT_SEC,
        auto_timeout_sec: float = DEFAULT_AUTO_TIMEOUT_SEC,
        control_rate_hz: float = 20.0,
    ) -> None:
        self.node = Node(node_name)
        self.supervisor = ControlSupervisor(
            teleop_timeout_sec=teleop_timeout_sec,
            auto_timeout_sec=auto_timeout_sec,
        )
        self._lock = threading.Lock()
        self._srv_lock = threading.Lock()
        self._clients: dict[tuple[Any, str], Any] = {}

        self._safety_pub = self.node.create_publisher(SafetyHeartbeat, "/safety/heartbeat", 10)
        self._teleop_pub = self.node.create_publisher(Twist, "/cmd_vel_teleop", 10)

        self._safety_status: dict[str, Any] = {}
        self._mission_status: dict[str, Any] = {}
        self._battery: dict[str, Any] = {}
        self._odom: dict[str, Any] = {}
        self._scan: dict[str, Any] | None = None
        self._map_raw: dict[str, Any] | None = None
        self._map_payload: dict[str, Any] | None = None
        self._map_rev: int = 0
        self._path: list[list[float]] = []
        self._rolling_goal: dict[str, float] | None = None
        self._vlm_history: deque[dict[str, Any]] = deque(maxlen=50)
        self._vlm_rev: int = 0
        self._diagnostics: dict[str, dict[str, Any]] = {}

        # On-demand CompressedImage subscriptions
        self._image_watch_counts: dict[str, int] = {}
        self._image_subs: dict[str, Any] = {}
        self._image_frames: dict[str, tuple[int, float, str, bytes]] = {}
        self._image_seq: int = 0

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self.node)

        map_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.node.create_subscription(SafetyStatus, "/safety/status", self._on_safety_status, 10)
        self.node.create_subscription(MissionStatus, "/mission/status", self._on_mission_status, 10)
        self.node.create_subscription(BatteryState, "/battery", self._on_battery, 10)
        self.node.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.node.create_subscription(LaserScan, "/scan", self._on_scan, 10)
        self.node.create_subscription(OccupancyGrid, "/map", self._on_map, map_qos)
        self.node.create_subscription(NavPath, "/plan", self._on_plan, 10)
        self.node.create_subscription(PoseStamped, "/mission/rolling_goal", self._on_rolling_goal, 10)
        self.node.create_subscription(VlmResult, "/vlm/result", self._on_vlm_result, 10)
        if DiagnosticArray is not None:
            self.node.create_subscription(DiagnosticArray, "/diagnostics", self._on_diagnostics, 10)

        self._control_timer = self.node.create_timer(1.0 / control_rate_hz, self._control_tick)
        self._executor: SingleThreadedExecutor | None = None
        self._spin_stop = threading.Event()
        self._spin_thread: threading.Thread | None = None
        self._last_mode_published: str = ""

    def start_spinner(self) -> None:
        if self._spin_thread is not None and self._spin_thread.is_alive():
            return
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self.node)
        self._spin_stop.clear()
        self._spin_thread = threading.Thread(
            target=self._spin_loop,
            name="r550_web_ros_spin",
            daemon=True,
        )
        self._spin_thread.start()

    def _spin_loop(self) -> None:
        assert self._executor is not None
        while not self._spin_stop.is_set() and rclpy.ok():
            try:
                self._executor.spin_once(timeout_sec=0.02)
            except Exception as exc:
                LOGGER.debug("ROS spin error: %s", exc)

    def close(self) -> None:
        self.supervisor.disarm_to_idle()
        self._publish_control(self.supervisor.snapshot(), force_zero=True)
        try:
            self._control_timer.cancel()
        except Exception:
            pass
        self._spin_stop.set()
        if self._spin_thread is not None:
            self._spin_thread.join(timeout=2.0)
            self._spin_thread = None
        if self._executor is not None:
            try:
                self._executor.shutdown()
            except Exception:
                pass
            self._executor = None

    # ---- ROS Callbacks ----

    def _on_safety_status(self, msg: SafetyStatus) -> None:
        with self._lock:
            self._safety_status = {
                "mode": msg.mode,
                "active_source": msg.active_source,
                "block_reason": msg.block_reason,
                "commands_enabled": bool(msg.commands_enabled),
                "authorized": bool(msg.authorized),
                "estop_latched": bool(msg.estop_latched),
                "low_voltage_tripped": bool(msg.low_voltage_tripped),
                "battery_voltage_raw": round(float(msg.battery_voltage_raw), 3),
                "battery_voltage_filtered": round(float(msg.battery_voltage_filtered), 3),
                "gyro_bias_ready": bool(msg.gyro_bias_ready),
                "gyro_bias_z": round(float(msg.gyro_bias_z), 5),
                "cmd_vx": round(float(msg.cmd_vx), 3),
                "cmd_wz": round(float(msg.cmd_wz), 3),
            }

    def _on_mission_status(self, msg: MissionStatus) -> None:
        with self._lock:
            self._mission_status = {
                "outer_mode": msg.outer_mode,
                "inner_state": msg.inner_state,
                "direction": msg.direction,
                "completed_laps": int(msg.completed_laps),
                "target_laps": int(msg.target_laps),
                "stop_reason": msg.stop_reason,
                "safety_authorized": bool(msg.safety_authorized),
                "visual_events_enabled": bool(msg.visual_events_enabled),
            }
        if (
            msg.outer_mode == "IDLE"
            and msg.stop_reason == "COMPLETED"
            and self.supervisor.snapshot()["mode"] == "AUTONOMOUS"
        ):
            self.supervisor.disarm_to_idle()

    def _on_battery(self, msg: BatteryState) -> None:
        volts = float(msg.voltage)
        pct = max(0.0, min(100.0, (volts - 10.0) / (12.6 - 10.0) * 100.0)) if math.isfinite(volts) else 0.0
        with self._lock:
            self._battery = {
                "voltage": round(volts, 3) if math.isfinite(volts) else 0.0,
                "percent": round(pct, 1),
                "low_alert": math.isfinite(volts) and volts < 11.0,
            }

    def _on_odom(self, msg: Odometry) -> None:
        t = msg.pose.pose.position
        q = msg.pose.pose.orientation
        tw = msg.twist.twist
        with self._lock:
            self._odom = {
                "x": round(float(t.x), 3),
                "y": round(float(t.y), 3),
                "yaw": round(_yaw_from_quat(q.x, q.y, q.z, q.w), 3),
                "vx": round(float(tw.linear.x), 3),
                "wz": round(float(tw.angular.z), 3),
            }

    def _on_scan(self, msg: LaserScan) -> None:
        ranges = list(msg.ranges)
        step = max(1, len(ranges) // 240)
        pts: list[list[float]] = []
        ang = float(msg.angle_min)
        inc = float(msg.angle_increment)
        rmin = float(msg.range_min)
        rmax = float(msg.range_max)
        for i in range(0, len(ranges), step):
            r = float(ranges[i])
            if math.isfinite(r) and rmin <= r <= rmax:
                a = ang + i * inc
                pts.append([round(r * math.cos(a), 3), round(r * math.sin(a), 3)])
        with self._lock:
            self._scan = {"frame_id": msg.header.frame_id, "points": pts}

    def _on_map(self, msg: OccupancyGrid) -> None:
        w = int(msg.info.width)
        h = int(msg.info.height)
        res = float(msg.info.resolution)
        if w <= 0 or h <= 0 or res <= 0.0:
            return
        ox = float(msg.info.origin.position.x)
        oy = float(msg.info.origin.position.y)
        data = list(msg.data)
        # Compact uint8 encoding for WebSocket canvas: 0=free, 128=unknown, 255=occupied
        compact = bytes(
            128 if v < 0 else (255 if v >= 65 else 0)
            for v in data
        )
        with self._lock:
            self._map_rev += 1
            self._map_raw = {
                "width": w,
                "height": h,
                "resolution": res,
                "origin_x": ox,
                "origin_y": oy,
                "data": data,
            }
            self._map_payload = {
                "rev": self._map_rev,
                "width": w,
                "height": h,
                "resolution": res,
                "origin_x": ox,
                "origin_y": oy,
                "cells_b64": base64.b64encode(compact).decode("ascii"),
            }

    def _on_plan(self, msg: NavPath) -> None:
        pts = [
            [round(float(p.pose.position.x), 3), round(float(p.pose.position.y), 3)]
            for p in msg.poses
        ]
        with self._lock:
            self._path = pts

    def _on_rolling_goal(self, msg: PoseStamped) -> None:
        q = msg.pose.orientation
        with self._lock:
            self._rolling_goal = {
                "x": round(float(msg.pose.position.x), 3),
                "y": round(float(msg.pose.position.y), 3),
                "yaw": round(_yaw_from_quat(q.x, q.y, q.z, q.w), 3),
            }

    def _on_vlm_result(self, msg: VlmResult) -> None:
        img_bytes = bytes(msg.image.data)
        fmt = (msg.image.format or "jpeg").lower()
        mime = "image/png" if "png" in fmt else "image/jpeg"
        img_b64 = (
            f"data:{mime};base64,{base64.b64encode(img_bytes).decode('ascii')}"
            if img_bytes
            else ""
        )
        item = {
            "seq": self._vlm_rev + 1,
            "stamp_sec": float(msg.stamp.sec) + float(msg.stamp.nanosec) * 1e-9,
            "prompt": msg.prompt,
            "language": msg.language,
            "model": msg.model,
            "response_text": msg.response_text,
            "latency_sec": round(float(msg.latency_sec), 3),
            "success": bool(msg.success),
            "error_message": msg.error_message,
            "image_b64": img_b64,
        }
        with self._lock:
            self._vlm_rev += 1
            self._vlm_history.appendleft(item)

    def _on_diagnostics(self, msg: Any) -> None:
        now = time.monotonic()
        level_map = {0: "OK", 1: "WARN", 2: "ERROR", 3: "STALE"}
        updates: dict[str, dict[str, Any]] = {}
        for st in getattr(msg, "status", []):
            raw_lvl = getattr(st, "level", 0)
            if isinstance(raw_lvl, (bytes, bytearray)) and raw_lvl:
                lvl_int = int(raw_lvl[0])
            else:
                try:
                    lvl_int = int(raw_lvl)
                except (TypeError, ValueError):
                    lvl_int = 3
            name = str(getattr(st, "name", "") or "unknown")
            values = {
                str(kv.key): str(kv.value)
                for kv in getattr(st, "values", [])
                if hasattr(kv, "key") and hasattr(kv, "value")
            }
            updates[name] = {
                "name": name,
                "level": level_map.get(lvl_int, "STALE"),
                "message": str(getattr(st, "message", "")),
                "hardware_id": str(getattr(st, "hardware_id", "")),
                "values": values,
                "updated_at": now,
            }
        if updates:
            with self._lock:
                self._diagnostics.update(updates)

    # ---- On-demand CompressedImage Watching ----

    def register_image_watch(self, topic: str) -> None:
        topic = topic.strip()
        if not topic:
            return
        with self._lock:
            count = self._image_watch_counts.get(topic, 0) + 1
            self._image_watch_counts[topic] = count
            if count == 1 and topic not in self._image_subs:
                sub = self.node.create_subscription(
                    CompressedImage,
                    topic,
                    lambda msg, t=topic: self._on_compressed_image(t, msg),
                    5,
                )
                self._image_subs[topic] = sub

    def unregister_image_watch(self, topic: str) -> None:
        topic = topic.strip()
        if not topic:
            return
        sub = None
        with self._lock:
            count = self._image_watch_counts.get(topic, 0)
            if count <= 1:
                self._image_watch_counts.pop(topic, None)
                sub = self._image_subs.pop(topic, None)
                self._image_frames.pop(topic, None)
            else:
                self._image_watch_counts[topic] = count - 1
        if sub is not None:
            try:
                self.node.destroy_subscription(sub)
            except Exception:
                pass

    def _on_compressed_image(self, topic: str, msg: CompressedImage) -> None:
        with self._lock:
            if self._image_watch_counts.get(topic, 0) <= 0:
                return
            self._image_seq += 1
            self._image_frames[topic] = (
                self._image_seq,
                time.monotonic(),
                msg.format or "jpeg",
                bytes(msg.data),
            )

    def get_latest_image(self, topic: str, last_seq: int = 0) -> dict[str, Any] | None:
        with self._lock:
            frame = self._image_frames.get(topic)
            if frame is None or frame[0] <= last_seq:
                return None
            seq, ts, fmt, raw = frame
        return {
            "type": "image",
            "topic": topic,
            "seq": seq,
            "ts": ts,
            "format": fmt,
            "data_b64": base64.b64encode(raw).decode("ascii"),
        }

    # ---- Control & Safety Publishing ----

    def _publish_control(self, decision: dict[str, Any], *, force_zero: bool = False) -> None:
        now_msg = self.node.get_clock().now().to_msg()
        hb = SafetyHeartbeat()
        hb.stamp = now_msg
        hb.mode = str(decision["mode"])
        hb.strict_hold = bool(decision["strict_hold"])
        hb.source = "web_console"
        self._safety_pub.publish(hb)

        twist = Twist()
        if not force_zero and decision["mode"] == "TELEOP":
            twist.linear.x = float(decision["vx"])
            twist.angular.z = float(decision["wz"])
            self._teleop_pub.publish(twist)
        elif force_zero or self._last_mode_published == "TELEOP":
            self._teleop_pub.publish(twist)

        self._last_mode_published = hb.mode

    def _control_tick(self) -> None:
        now = time.monotonic()
        event, decision = self.supervisor.step(now)
        if event in ("teleop_timeout", "autonomous_timeout"):
            LOGGER.warning("Web control safety transition: %s", event)
            self._publish_control(decision, force_zero=True)
            if event == "autonomous_timeout":
                self._fire_mission_estop()
            return
        if decision["mode"] != "IDLE" or self._last_mode_published != "IDLE":
            self._publish_control(decision)

    def handle_ws_teleop(
        self,
        conn_id: int,
        action: str | None = None,
        *,
        speed: float | None = None,
        turn_radius: float | None = None,
        vx: float | None = None,
        wz: float | None = None,
    ) -> dict[str, Any]:
        decision = self.supervisor.on_teleop(
            conn_id,
            action,
            time.monotonic(),
            speed=speed,
            turn_radius=turn_radius,
            vx=vx,
            wz=wz,
        )
        self._publish_control(decision, force_zero=(decision["mode"] != "TELEOP"))
        return decision

    def handle_ws_heartbeat(
        self,
        conn_id: int,
        *,
        strict_hold: bool | None = None,
        holding: bool | None = None,
    ) -> dict[str, Any]:
        decision = self.supervisor.on_heartbeat(
            conn_id,
            time.monotonic(),
            strict_hold=strict_hold,
            holding=holding,
        )
        if decision["mode"] != "IDLE" or self._last_mode_published != "IDLE":
            self._publish_control(decision)
        return decision

    def handle_ws_ping(self, conn_id: int) -> dict[str, Any]:
        decision = self.supervisor.on_ping(conn_id, time.monotonic())
        if decision["mode"] == "AUTONOMOUS" and not decision["strict_hold"]:
            self._publish_control(decision)
        return decision

    def handle_ws_stop(self, conn_id: int) -> dict[str, Any]:
        decision = self.supervisor.on_stop(conn_id)
        self._publish_control(decision, force_zero=True)
        return decision

    def handle_ws_disconnect(self, conn_id: int) -> None:
        event, decision = self.supervisor.on_disconnect(conn_id)
        if event is not None:
            LOGGER.warning("Control WS disconnected (%s); forcing safe state", event)
            self._publish_control(decision, force_zero=True)
            if event == "autonomous_disconnect":
                self._fire_mission_estop()

    def trigger_estop(self, reason: str = "web_estop") -> dict[str, Any]:
        decision = self.supervisor.trigger_estop(reason)
        self._publish_control(decision, force_zero=True)
        self._fire_mission_estop()
        return decision

    def _fire_mission_estop(self) -> None:
        req = SetMissionMode.Request(
            mode="ESTOP",
            target_laps=0,
            direction="auto",
            visual_events_enabled=False,
        )
        self.call_service_fire_and_forget(SetMissionMode, "/mission/set_mode", req)

    # ---- Telemetry Snapshots ----

    def _lookup_pose(self) -> dict[str, float] | None:
        for parent in ("map", "odom"):
            try:
                tf = self._tf_buffer.lookup_transform(parent, "base_link", rclpy.time.Time())
                t = tf.transform.translation
                q = tf.transform.rotation
                return {
                    "frame": parent,
                    "x": round(float(t.x), 3),
                    "y": round(float(t.y), 3),
                    "yaw": round(_yaw_from_quat(q.x, q.y, q.z, q.w), 3),
                }
            except Exception:
                continue
        return None

    def get_status_snapshot(self) -> dict[str, Any]:
        with self._lock:
            safety = dict(self._safety_status)
            mission = dict(self._mission_status)
            battery = dict(self._battery)
            odom = dict(self._odom)
            vlm_latest = dict(self._vlm_history[0]) if self._vlm_history else None
            vlm_count = len(self._vlm_history)
        if not battery and safety:
            volts = float(safety.get("battery_voltage_filtered", 0.0))
            pct = max(0.0, min(100.0, (volts - 10.0) / 2.6 * 100.0)) if volts > 0 else 0.0
            battery = {
                "voltage": round(volts, 3),
                "percent": round(pct, 1),
                "low_alert": 0.0 < volts < 11.0,
            }
        return {
            "safety": safety,
            "mission": mission,
            "battery": battery,
            "odom": odom,
            "control": self.supervisor.snapshot(),
            "vlm_latest": vlm_latest,
            "vlm_count": vlm_count,
        }

    def get_nav_snapshot(self, last_map_rev: int = -1) -> dict[str, Any]:
        pose = self._lookup_pose()
        with self._lock:
            if pose is None and self._odom:
                pose = {
                    "frame": "odom",
                    "x": self._odom.get("x", 0.0),
                    "y": self._odom.get("y", 0.0),
                    "yaw": self._odom.get("yaw", 0.0),
                }
            map_payload = (
                self._map_payload
                if self._map_payload is not None and self._map_rev != last_map_rev
                else None
            )
            return {
                "type": "nav",
                "pose": pose,
                "map": map_payload,
                "map_rev": self._map_rev,
                "scan": self._scan,
                "path": list(self._path),
                "rolling_goal": self._rolling_goal,
            }

    def get_map_raw(self) -> dict[str, Any] | None:
        with self._lock:
            return dict(self._map_raw) if self._map_raw is not None else None

    def get_vlm_history(self) -> tuple[int, list[dict[str, Any]]]:
        with self._lock:
            return self._vlm_rev, list(self._vlm_history)

    def get_ros_health_snapshot(self) -> dict[str, Any]:
        """Return a read-only summary of active ROS nodes and `/diagnostics` health."""
        nodes: list[str] = []
        try:
            pairs = self.node.get_node_names_and_namespaces()
            formatted = set()
            for name, ns in pairs:
                clean_ns = str(ns or "/").rstrip("/")
                formatted.add(f"{clean_ns}/{name}" if clean_ns else f"/{name}")
            nodes = sorted(formatted)
        except Exception:
            nodes = []

        now = time.monotonic()
        with self._lock:
            diag_items = [
                {
                    "name": item["name"],
                    "level": item["level"],
                    "message": item["message"],
                    "hardware_id": item["hardware_id"],
                    "values": dict(item["values"]),
                    "age_sec": round(max(0.0, now - item["updated_at"]), 1),
                }
                for item in self._diagnostics.values()
            ]
        diag_items.sort(key=lambda d: d["name"])

        levels = {d["level"] for d in diag_items}
        if "ERROR" in levels:
            overall = "ERROR"
        elif "WARN" in levels or "STALE" in levels:
            overall = "WARN"
        elif "OK" in levels:
            overall = "OK"
        else:
            overall = "UNKNOWN"

        return {
            "status": overall,
            "node_count": len(nodes),
            "nodes": nodes,
            "diagnostics": diag_items,
        }

    # ---- Async ROS Service Client Helpers ----

    def _get_client(self, srv_type: Any, srv_name: str) -> Any:
        key = (srv_type, srv_name)
        with self._srv_lock:
            cli = self._clients.get(key)
            if cli is None:
                cli = self.node.create_client(srv_type, srv_name)
                self._clients[key] = cli
            return cli

    def call_service_fire_and_forget(self, srv_type: Any, srv_name: str, req: Any) -> None:
        cli = self._get_client(srv_type, srv_name)
        if cli.service_is_ready():
            cli.call_async(req)

    async def call_service(
        self,
        srv_type: Any,
        srv_name: str,
        req: Any,
        *,
        timeout_sec: float = 1.5,
    ) -> Any:
        cli = self._get_client(srv_type, srv_name)
        deadline = time.monotonic() + min(0.6, timeout_sec)
        while not cli.service_is_ready():
            if time.monotonic() >= deadline:
                raise TimeoutError(f"Service {srv_name} unavailable")
            await asyncio.sleep(0.02)

        loop = asyncio.get_running_loop()
        cfut: concurrent.futures.Future[Any] = concurrent.futures.Future()
        ros_fut = cli.call_async(req)

        def _done_cb(f: Any) -> None:
            try:
                res = f.result()
            except Exception as exc:
                if not cfut.done():
                    cfut.set_exception(exc)
            else:
                if not cfut.done():
                    cfut.set_result(res)

        ros_fut.add_done_callback(_done_cb)
        return await asyncio.wait_for(asyncio.wrap_future(cfut, loop=loop), timeout=timeout_sec)
