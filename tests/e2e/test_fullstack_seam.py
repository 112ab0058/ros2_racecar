"""Full-stack primary seam E2E test inside r550-ros2:sim.

Exercises:
  r550_web (HTTPS/WSS uvicorn) <-> r550_bringup/sim_stack.launch.py (Gazebo Harmonic,
  r550_sim, r550_base safety_gate_node, r550_navigation EKF+SLAM+Nav2, r550_mission,
  r550_vlm) <-> Fake OpenAI/Ollama HTTP server, verified against /sim/ground_truth
  and /cmd_vel_safe.
"""

from __future__ import annotations

import asyncio
import contextlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import logging
import math
import os
from pathlib import Path
import signal
import socket
import ssl
import threading
import time
from typing import Any

from geometry_msgs.msg import Point, Twist
import httpx
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
import pytest
from r550_msgs.msg import ColorDetection, ColorDetectionArray, MissionStatus, SafetyStatus
from r550_msgs.srv import SetMissionMode
from rcl_interfaces.msg import ParameterEvent
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_srvs.srv import Trigger
import uvicorn
import websockets
import yaml

from r550_web.auth import ensure_token
from r550_web.certs import CertManager
from r550_web.ros_bridge import RosBridge
from r550_web.schema_registry import SchemaRegistry
from r550_web.server import create_app
from r550_web.stack_manager import StackManager, _pgid_alive


REPO_ROOT = Path(__file__).resolve().parents[2]
E2E_DOMAIN_ID = 73

# Track & vehicle footprint constants from reference_constants.md / r550_track.sdf
OUTER_HALF_SIZE = 0.80
ISLAND_HALF_SIZE = 0.20
FOOTPRINT_CORNERS = (
    (-0.031, -0.095),
    (0.240, -0.095),
    (0.240, 0.095),
    (-0.031, 0.095),
)


def _free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def _point_to_aabb_dist(px: float, py: float, half: float) -> float:
    dx = max(0.0, abs(px) - half)
    dy = max(0.0, abs(py) - half)
    return math.hypot(dx, dy)


def _footprint_wall_clearance(x: float, y: float, yaw: float) -> float:
    """Minimum distance (m) from the R550 footprint edges to outer walls and center island."""
    c = math.cos(yaw)
    s = math.sin(yaw)
    world_corners = [
        (x + lx * c - ly * s, y + lx * s + ly * c) for lx, ly in FOOTPRINT_CORNERS
    ]
    min_clr = float("inf")
    n = len(world_corners)
    for i in range(n):
        x0, y0 = world_corners[i]
        x1, y1 = world_corners[(i + 1) % n]
        # Sample along each footprint edge (0.271 m long -> 10 steps ~2.7 cm apart)
        for step in range(11):
            t = step / 10.0
            px = x0 + t * (x1 - x0)
            py = y0 + t * (y1 - y0)
            outer_clr = min(OUTER_HALF_SIZE - abs(px), OUTER_HALF_SIZE - abs(py))
            island_clr = _point_to_aabb_dist(px, py, ISLAND_HALF_SIZE)
            min_clr = min(min_clr, outer_clr, island_clr)
    return min_clr


class _FakeOpenAIServer:
    """Local fake OpenAI /v1/chat/completions + Ollama /api/generate HTTP server."""

    def __init__(self, *, response_text: str = "Track corridor clear.") -> None:
        self.response_text = response_text
        self.lock = threading.Lock()
        self.chat_requests: list[dict[str, Any]] = []
        self.unload_requests: list[dict[str, Any]] = []
        self.on_unload_cb = None

        outer = self

        class _Handler(BaseHTTPRequestHandler):
            def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
                return

            def do_POST(self) -> None:  # noqa: N802
                length = int(self.headers.get("Content-Length", "0"))
                raw = self.rfile.read(length).decode("utf-8") if length else "{}"
                payload = json.loads(raw)
                if self.path.endswith("/chat/completions"):
                    with outer.lock:
                        outer.chat_requests.append(payload)
                    body = json.dumps(
                        {
                            "id": "chatcmpl-e2e",
                            "object": "chat.completion",
                            "choices": [
                                {
                                    "index": 0,
                                    "message": {
                                        "role": "assistant",
                                        "content": outer.response_text,
                                    },
                                    "finish_reason": "stop",
                                }
                            ],
                        }
                    ).encode("utf-8")
                    self.send_response(200)
                    self.send_header("Content-Type", "application/json")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                elif self.path.endswith("/api/generate"):
                    if outer.on_unload_cb is not None:
                        outer.on_unload_cb()
                    with outer.lock:
                        outer.unload_requests.append(payload)
                    body = json.dumps({"done": True}).encode("utf-8")
                    self.send_response(200)
                    self.send_header("Content-Type", "application/json")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                else:
                    self.send_response(404)
                    self.end_headers()

        self._httpd = ThreadingHTTPServer(("127.0.0.1", 0), _Handler)
        self.port = int(self._httpd.server_address[1])
        self.base_url = f"http://127.0.0.1:{self.port}/v1"
        self._thread = threading.Thread(target=self._httpd.serve_forever, daemon=True)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._httpd.shutdown()
        self._httpd.server_close()
        self._thread.join(timeout=2.0)


class _ProbeNode(Node):
    """Observer ROS 2 node for verifying live topics, Nav2 readiness, and ground_truth."""

    def __init__(self) -> None:
        super().__init__("r550_e2e_probe")
        self.lock = threading.Lock()
        self.truths: list[tuple[float, float, float]] = []
        self.cmd_safe: list[tuple[float, float, float]] = []
        self.safety_msgs: list[SafetyStatus] = []
        self.mission_msgs: list[MissionStatus] = []
        self.mission_inner_states: list[str] = []
        self.odom_count = 0
        self.scan_count = 0
        self.cam_count = 0
        self.map_count = 0
        self.vlm_paused_events: list[tuple[float, bool]] = []
        self._recording_run = False
        self.run_truths: list[tuple[float, float, float]] = []
        self.run_cmds: list[tuple[float, float]] = []

        map_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(Odometry, "/sim/ground_truth", self._on_truth, 20)
        self.create_subscription(Twist, "/cmd_vel_safe", self._on_cmd_safe, 20)
        self.create_subscription(SafetyStatus, "/safety/status", self._on_safety, 20)
        self.create_subscription(MissionStatus, "/mission/status", self._on_mission, 20)
        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.create_subscription(CompressedImage, "/camera/image/compressed", self._on_cam, 10)
        self.create_subscription(OccupancyGrid, "/map", self._on_map, map_qos)
        self.create_subscription(ParameterEvent, "/parameter_events", self._on_param_event, 50)

        self.nav_client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.mission_srv = self.create_client(SetMissionMode, "/mission/set_mode")
        self.slam_reset_srv = self.create_client(Trigger, "/slam_toolbox/reset")
        self.perception_pub = self.create_publisher(ColorDetectionArray, "/perception/targets", 10)
        self.base_param_cli = self.create_client(GetParameters, "/safety_gate_node/get_parameters")
        self.vlm_param_cli = self.create_client(GetParameters, "/r550_vlm/get_parameters")
        self.lifecycle_clients = {
            name: self.create_client(GetState, f"/{name}/get_state")
            for name in (
                "slam_toolbox",
                "controller_server",
                "planner_server",
                "behavior_server",
                "bt_navigator",
            )
        }

    def start_run_capture(self) -> None:
        with self.lock:
            self.run_truths.clear()
            self.run_cmds.clear()
            self._recording_run = True

    def stop_run_capture(self) -> tuple[list[tuple[float, float, float]], list[tuple[float, float]]]:
        with self.lock:
            self._recording_run = False
            return list(self.run_truths), list(self.run_cmds)

    def reset_counters(self) -> None:
        with self.lock:
            self.truths.clear()
            self.cmd_safe.clear()
            self.safety_msgs.clear()
            self.mission_msgs.clear()
            self.mission_inner_states.clear()
            self.odom_count = 0
            self.cam_count = 0
            self.map_count = 0

    def publish_pink_targets(self) -> None:
        """Publish synthetic L2 /perception/targets PINK landmarks in map frame."""
        msg = ColorDetectionArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        for map_x, map_y in ((-0.11, -0.70), (0.21, -0.70)):
            det = ColorDetection()
            det.color = "PINK"
            det.area = 1200.0
            det.azimuth_rad = 0.0
            det.has_3d_point = True
            det.map_point = Point(x=map_x, y=map_y, z=0.10)
            msg.detections.append(det)
        self.perception_pub.publish(msg)

    def _on_truth(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        sample = (float(p.x), float(p.y), yaw)
        with self.lock:
            self.truths.append(sample)
            if self._recording_run:
                self.run_truths.append(sample)

    def _on_cmd_safe(self, msg: Twist) -> None:
        vx = float(msg.linear.x)
        wz = float(msg.angular.z)
        with self.lock:
            self.cmd_safe.append((time.monotonic(), vx, wz))
            if self._recording_run:
                self.run_cmds.append((vx, wz))

    def _on_safety(self, msg: SafetyStatus) -> None:
        with self.lock:
            self.safety_msgs.append(msg)

    def _on_mission(self, msg: MissionStatus) -> None:
        with self.lock:
            self.mission_msgs.append(msg)
            self.mission_inner_states.append(msg.inner_state)

    def _on_odom(self, _msg: Odometry) -> None:
        with self.lock:
            self.odom_count += 1

    def _on_cam(self, _msg: CompressedImage) -> None:
        with self.lock:
            self.cam_count += 1

    def _on_map(self, _msg: OccupancyGrid) -> None:
        with self.lock:
            self.map_count += 1

    def _on_param_event(self, msg: ParameterEvent) -> None:
        if msg.node.endswith("r550_vlm"):
            for p in msg.changed_parameters:
                if p.name == "paused":
                    with self.lock:
                        self.vlm_paused_events.append((time.monotonic(), bool(p.value.bool_value)))

    def get_param_double(self, cli: Any, name: str, timeout: float = 3.0) -> float:
        assert cli.wait_for_service(timeout_sec=timeout)
        fut = cli.call_async(GetParameters.Request(names=[name]))
        deadline = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        assert fut.done() and fut.result() is not None
        return float(fut.result().values[0].double_value)

    def get_param_bool(self, cli: Any, name: str, timeout: float = 3.0) -> bool:
        assert cli.wait_for_service(timeout_sec=timeout)
        fut = cli.call_async(GetParameters.Request(names=[name]))
        deadline = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        assert fut.done() and fut.result() is not None
        return bool(fut.result().values[0].bool_value)


def _force_kill_pgid(pgid: int) -> None:
    """Terminate a process group via SIGINT first, then SIGTERM/SIGKILL if stragglers remain."""
    with contextlib.suppress(ProcessLookupError):
        os.killpg(pgid, signal.SIGINT)
    deadline = time.monotonic() + 4.0
    while _pgid_alive(pgid) and time.monotonic() < deadline:
        time.sleep(0.05)
    if _pgid_alive(pgid):
        with contextlib.suppress(ProcessLookupError):
            os.killpg(pgid, signal.SIGTERM)
        deadline2 = time.monotonic() + 2.0
        while _pgid_alive(pgid) and time.monotonic() < deadline2:
            time.sleep(0.05)
    if _pgid_alive(pgid):
        with contextlib.suppress(ProcessLookupError):
            os.killpg(pgid, signal.SIGKILL)


def _wait_stack_ready(
    probe: _ProbeNode,
    *,
    require_vlm: bool = True,
    timeout_sec: float = 55.0,
) -> None:
    deadline = time.monotonic() + timeout_sec
    active_states = {name: False for name in probe.lifecycle_clients}
    while time.monotonic() < deadline:
        with probe.lock:
            ready_topics = (
                len(probe.truths) > 0
                and len(probe.safety_msgs) > 0
                and len(probe.mission_msgs) > 0
                and probe.odom_count > 0
                and probe.cam_count > 0
                and probe.map_count > 0
            )
        for name, cli in probe.lifecycle_clients.items():
            if not active_states[name] and cli.service_is_ready():
                fut = cli.call_async(GetState.Request())
                f_end = min(deadline, time.monotonic() + 0.5)
                while not fut.done() and time.monotonic() < f_end:
                    time.sleep(0.02)
                if fut.done() and fut.result() is not None:
                    active_states[name] = fut.result().current_state.id == 3

        vlm_ok = (not require_vlm) or probe.vlm_param_cli.service_is_ready()
        if (
            ready_topics
            and all(active_states.values())
            and probe.nav_client.server_is_ready()
            and probe.mission_srv.service_is_ready()
            and vlm_ok
        ):
            return
        time.sleep(0.15)
    with probe.lock:
        raise AssertionError(
            f"sim_stack not ready within {timeout_sec}s: "
            f"truths={len(probe.truths)} safety={len(probe.safety_msgs)} "
            f"mission={len(probe.mission_msgs)} odom={probe.odom_count} "
            f"cam={probe.cam_count} map={probe.map_count} "
            f"lifecycle={active_states} "
            f"nav={probe.nav_client.server_is_ready()} "
            f"mission_srv={probe.mission_srv.service_is_ready()} "
            f"vlm_srv={probe.vlm_param_cli.service_is_ready()}"
        )


def _stop_stack_and_assert_no_orphans(
    client: httpx.Client,
    base_url: str,
    token: str,
    pgid: int | None,
) -> None:
    resp = client.post(f"{base_url}/api/stack/stop?k={token}", timeout=10.0)
    assert resp.status_code == 200
    assert resp.json()["ok"] is True
    if pgid is not None:
        deadline = time.monotonic() + 5.0
        while _pgid_alive(pgid) and time.monotonic() < deadline:
            time.sleep(0.05)
        assert not _pgid_alive(pgid), f"Orphan processes still alive in pgid={pgid}"


async def _run_autonomous_lap_over_ws(
    base_url: str,
    ws_base: str,
    token: str,
    ca_ctx: ssl.SSLContext,
    probe: _ProbeNode,
    *,
    direction: str,
    target_laps: int = 2,
    visual_events_enabled: bool = False,
    timeout_sec: float = 95.0,
    on_tick_cb=None,
) -> MissionStatus:
    """Arm mission over REST and maintain 10 Hz /ws/control heartbeat until completion."""
    async with httpx.AsyncClient(verify=ca_ctx, timeout=5.0) as aclient:
        arm_resp = await aclient.post(
            f"{base_url}/api/mission/arm?k={token}",
            json={
                "target_laps": target_laps,
                "direction": direction,
                "visual_events_enabled": visual_events_enabled,
                "strict_hold": False,
            },
        )
        assert arm_resp.status_code == 200, arm_resp.text
        assert arm_resp.json()["ok"] is True

    async with websockets.connect(f"{ws_base}/ws/control?k={token}", ssl=ca_ctx) as ws:
        deadline = time.monotonic() + timeout_sec
        saw_autonomous = False
        while time.monotonic() < deadline:
            await ws.send(json.dumps({"type": "heartbeat", "ts": time.monotonic() * 1000.0}))
            pong = json.loads(await asyncio.wait_for(ws.recv(), timeout=2.0))
            assert pong["type"] == "pong"

            if on_tick_cb is not None:
                await on_tick_cb()

            with probe.lock:
                latest_mission = probe.mission_msgs[-1] if probe.mission_msgs else None
            if latest_mission is not None:
                if latest_mission.outer_mode == "AUTONOMOUS":
                    saw_autonomous = True
                if latest_mission.outer_mode == "ESTOP":
                    raise AssertionError(
                        f"Unexpected ESTOP during {direction} lap: {latest_mission.stop_reason}"
                    )
                if (
                    saw_autonomous
                    and latest_mission.outer_mode == "IDLE"
                    and latest_mission.stop_reason == "COMPLETED"
                ):
                    return latest_mission
            await asyncio.sleep(0.1)

    with probe.lock:
        last = probe.mission_msgs[-1] if probe.mission_msgs else None
    raise AssertionError(
        f"Mission ({direction}, {target_laps} laps) did not complete within {timeout_sec}s; last={last}"
    )


def _assert_lap_metrics(
    truths: list[tuple[float, float, float]],
    cmds: list[tuple[float, float]],
    label: str,
) -> None:
    assert len(truths) >= 20, f"{label}: insufficient /sim/ground_truth samples ({len(truths)})"
    min_clr = min(_footprint_wall_clearance(x, y, yaw) for x, y, yaw in truths)
    assert min_clr > 0.03, f"{label}: min wall clearance {min_clr:.4f} m <= 0.03 m"

    slow_wz = [abs(wz) for vx, wz in cmds if abs(vx) < 0.02]
    max_slow_wz = max(slow_wz) if slow_wz else 0.0
    assert max_slow_wz == 0.0, f"{label}: non-zero wz while slow (|vx|<0.02): {max_slow_wz}"


def test_fullstack_primary_seam_e2e(tmp_path: Path) -> None:
    """Full-stack seam: Auth, Preflight, Schema, Dual Safety/ESTOP, 2-Lap CCW+CW, VLM sidecar."""
    ws_dir = tmp_path / "ws"
    var_dir = tmp_path / "var"
    schema_dir = tmp_path / "extra_schemas"
    ws_dir.mkdir(parents=True)
    var_dir.mkdir(parents=True)
    schema_dir.mkdir(parents=True)
    (ws_dir / "BUILD_INFO.json").write_text(
        json.dumps(
            {
                "branch": "feat/m4-e2e-and-docs",
                "commit": "e2e-verify",
                "dirty": False,
                "built_at": "2026-12-08T00:00:00Z",
                "packages": ["r550_msgs", "r550_base", "r550_bringup"],
            }
        ),
        encoding="utf-8",
    )

    certs_dir = var_dir / "certs"
    token = ensure_token(certs_dir)
    cert_mgr = CertManager(
        certs_dir,
        dns_names=("localhost",),
        address_provider=lambda: ["127.0.0.1"],
    )

    base_launch_ccw = [
        "ros2",
        "launch",
        "r550_bringup",
        "sim_stack.launch.py",
        "headless:=true",
        "world:=track",
        "x:=-0.60",
        "y:=-0.55",
        "yaw:=0.0",
        "launch_vlm:=true",
        "vlm_paused:=true",
        "launch_web:=false",
    ]
    base_launch_cw = [
        "ros2",
        "launch",
        "r550_bringup",
        "sim_stack.launch.py",
        "headless:=true",
        "world:=track",
        "x:=-0.50",
        "y:=0.50",
        "yaw:=0.0",
        "launch_vlm:=false",
        "launch_web:=false",
    ]

    stack_mgr = StackManager(
        ws_dir=ws_dir,
        var_dir=var_dir,
        launch_cmd=base_launch_ccw,
        sim_mode=True,
    )
    schema_reg = SchemaRegistry(
        var_dir=var_dir,
        extra_dirs=[schema_dir],
        use_ament_index=True,
    )

    fake_vlm = _FakeOpenAIServer(response_text="E2E 賽道走廊暢通")
    fake_vlm.start()

    # Capture server logs to verify token redaction
    log_records: list[str] = []

    class _CapHandler(logging.Handler):
        def emit(self, record: logging.LogRecord) -> None:
            log_records.append(self.format(record))

    cap_handler = _CapHandler()
    logging.getLogger().addHandler(cap_handler)

    prev_domain = os.environ.get("ROS_DOMAIN_ID")
    os.environ["ROS_DOMAIN_ID"] = str(E2E_DOMAIN_ID)
    rclpy.init(domain_id=E2E_DOMAIN_ID)

    bridge = RosBridge(teleop_timeout_sec=0.25, auto_timeout_sec=0.40)
    probe = _ProbeNode()
    executor = SingleThreadedExecutor()
    executor.add_node(bridge.node)
    executor.add_node(probe)
    spin_stop = threading.Event()

    def _spin() -> None:
        while not spin_stop.is_set() and rclpy.ok():
            executor.spin_once(timeout_sec=0.02)

    spin_thread = threading.Thread(target=_spin, daemon=True)
    spin_thread.start()

    port = _free_port()
    app = create_app(
        token=token,
        cert_manager=cert_mgr,
        stack_manager=stack_mgr,
        schema_registry=schema_reg,
        ros_bridge=bridge,
    )
    uv_config = uvicorn.Config(
        app,
        host="127.0.0.1",
        port=port,
        log_level="info",
        ssl_keyfile=str(cert_mgr.server_key),
        ssl_certfile=str(cert_mgr.server_crt),
    )
    server = uvicorn.Server(uv_config)
    srv_thread = threading.Thread(target=server.run, daemon=True)
    srv_thread.start()

    base_url = f"https://127.0.0.1:{port}"
    ws_base = f"wss://127.0.0.1:{port}"
    ca_ctx = ssl.create_default_context(cafile=str(cert_mgr.ca_crt))

    deadline = time.monotonic() + 8.0
    while time.monotonic() < deadline:
        try:
            if httpx.get(f"{base_url}/api/health", verify=ca_ctx, timeout=0.5).status_code == 200:
                break
        except Exception:
            time.sleep(0.05)
    else:
        raise RuntimeError("Uvicorn server did not become healthy")

    active_pgids: list[int] = []
    try:
        with httpx.Client(verify=ca_ctx, timeout=5.0) as client:
            # ------------------------------------------------------------
            # (a) Auth & Public CA
            # ------------------------------------------------------------
            ca_resp = httpx.get(f"{base_url}/ca.crt", verify=False, timeout=2.0)
            assert ca_resp.status_code == 200
            assert ca_resp.content == cert_mgr.ca_crt.read_bytes()

            root_no_tok = client.get(f"{base_url}/")
            assert root_no_tok.status_code == 200
            assert "<form" in root_no_tok.text and token not in root_no_tok.text

            for static_path in ("/static/app.js", "/static/styles.css"):
                r_static = client.get(f"{base_url}{static_path}")
                assert r_static.status_code == 200
                assert token not in r_static.text

            for method, path in (
                ("GET", "/api/status"),
                ("GET", "/api/preflight"),
                ("GET", "/api/settings/schema"),
                ("POST", "/api/estop"),
            ):
                assert client.request(method, f"{base_url}{path}").status_code in (401, 403)
                assert (
                    client.request(method, f"{base_url}{path}?k=invalid_tok").status_code
                    in (401, 403)
                )

            async def _ws_reject() -> None:
                for ws_path in ("/ws/control", "/ws/telemetry"):
                    with pytest.raises(Exception):
                        async with websockets.connect(
                            f"{ws_base}{ws_path}?k=invalid_tok", ssl=ca_ctx
                        ):
                            pass

            asyncio.run(_ws_reject())

            # ------------------------------------------------------------
            # (b) Preflight & BUILD_INFO + Start sim_stack.launch.py
            # ------------------------------------------------------------
            pre = client.get(f"{base_url}/api/preflight?k={token}").json()
            assert pre["build_info"]["available"] is True
            assert pre["build_info"]["commit"] == "e2e-verify"

            # Check schemas BEFORE placing fake schema
            initial_groups = {
                g["group_id"]
                for g in client.get(f"{base_url}/api/settings/schema?k={token}").json()["groups"]
            }
            assert "e2e_fake_group" not in initial_groups

            start_res = client.post(
                f"{base_url}/api/stack/start?k={token}",
                json={"skip_preflight": True},
            )
            assert start_res.status_code == 200, start_res.text
            stack_pid = int(start_res.json()["pid"])
            pgid1 = os.getpgid(stack_pid)
            active_pgids.append(pgid1)

            _wait_stack_ready(probe, timeout_sec=50.0)

            # ------------------------------------------------------------
            # (f-1) VLM starts paused=True -> 0 HTTP calls even while frames arrive
            # ------------------------------------------------------------
            assert probe.get_param_bool(probe.vlm_param_cli, "paused") is True
            set_vlm = client.post(
                f"{base_url}/api/vlm/params?k={token}",
                json={"api_base_url": fake_vlm.base_url, "interval_sec": 0.4},
            )
            assert set_vlm.status_code == 200 and set_vlm.json()["ok"] is True
            cam_before = probe.cam_count
            time.sleep(1.2)
            assert probe.cam_count > cam_before, "Expected camera frames from Gazebo"
            with fake_vlm.lock:
                assert len(fake_vlm.chat_requests) == 0, "Paused VLM must make 0 HTTP calls"

            # ------------------------------------------------------------
            # (c) Dynamic settings_schema.yaml Discovery & Persistence
            # ------------------------------------------------------------
            fake_pkg_dir = schema_dir / "fake_e2e_pkg"
            fake_pkg_dir.mkdir(parents=True)
            (fake_pkg_dir / "settings_schema.yaml").write_text(
                """
group_id: e2e_fake_group
title: "E2E 動態測試群組"
node: "/safety_gate_node"
fields:
  - name: max_vx
    label: "Max Vx"
    type: slider
    min: 0.05
    max: 0.35
    step: 0.01
""".strip()
                + "\n",
                encoding="utf-8",
            )
            groups_after = {
                g["group_id"]
                for g in client.get(f"{base_url}/api/settings/schema?k={token}").json()["groups"]
            }
            assert {"base_safety", "lidar", "nav_controller", "mission", "vlm"}.issubset(
                groups_after
            )
            assert "e2e_fake_group" in groups_after

            apply_r = client.post(
                f"{base_url}/api/settings/apply?k={token}",
                json={"node": "/safety_gate_node", "values": {"max_vx": 0.27}},
            )
            assert apply_r.status_code == 200 and apply_r.json()["ok"] is True
            assert probe.get_param_double(probe.base_param_cli, "max_vx") == pytest.approx(0.27)

            save_r = client.post(
                f"{base_url}/api/settings/save?k={token}",
                json={"node": "/safety_gate_node", "values": {"max_vx": 0.27}},
            )
            assert save_r.status_code == 200 and save_r.json()["ok"] is True
            overrides_path = var_dir / "config" / "overrides.yaml"
            assert overrides_path.is_file()
            saved_yaml = yaml.safe_load(overrides_path.read_text(encoding="utf-8"))
            assert saved_yaml["/safety_gate_node"]["ros__parameters"]["max_vx"] == pytest.approx(0.27)

            reset_r = client.post(
                f"{base_url}/api/settings/reset?k={token}",
                json={"node": "/safety_gate_node"},
            )
            assert reset_r.status_code == 200 and reset_r.json()["ok"] is True
            saved_after_reset = yaml.safe_load(overrides_path.read_text(encoding="utf-8")) or {}
            assert "/safety_gate_node" not in saved_after_reset

            # Restore max_vx=0.30 for lap runs
            assert (
                client.post(
                    f"{base_url}/api/settings/apply?k={token}",
                    json={"node": "/safety_gate_node", "values": {"max_vx": 0.30}},
                ).json()["ok"]
                is True
            )

            # ------------------------------------------------------------
            # (d) Dual-Mode Safety Heartbeat & Global E-STOP
            # ------------------------------------------------------------
            async def _test_safety_seams() -> None:
                # 1. TELEOP strict hold < 0.35 s
                async with websockets.connect(f"{ws_base}/ws/control?k={token}", ssl=ca_ctx) as ws:
                    last_ping = time.monotonic()
                    for _ in range(5):
                        last_ping = time.monotonic()
                        await ws.send(
                            json.dumps(
                                {
                                    "type": "teleop",
                                    "action": "straight",
                                    "speed": 0.12,
                                    "ts": last_ping * 1000.0,
                                }
                            )
                        )
                        pong = json.loads(await ws.recv())
                        assert pong["type"] == "pong"
                        await asyncio.sleep(0.08)

                    with probe.lock:
                        assert any(vx > 0.05 for _, vx, _ in probe.cmd_safe)

                    # Stop sending teleop pings; /cmd_vel_safe must zero < 0.35 s
                    zero_at = None
                    stop_deadline = last_ping + 0.35
                    while time.monotonic() < stop_deadline:
                        with probe.lock:
                            recent_zero = [
                                t
                                for (t, vx, wz) in probe.cmd_safe
                                if t > last_ping and abs(vx) < 1e-6 and abs(wz) < 1e-6
                            ]
                            if recent_zero and probe.safety_msgs and probe.safety_msgs[-1].mode == "IDLE":
                                zero_at = recent_zero[0]
                                break
                        await asyncio.sleep(0.02)
                    assert zero_at is not None and (zero_at - last_ping) < 0.35

                # 2. AUTONOMOUS free tab switching + < 0.5 s disconnect ESTOP + Reset
                async with httpx.AsyncClient(verify=ca_ctx, timeout=5.0) as aclient:
                    arm = await aclient.post(
                        f"{base_url}/api/mission/arm?k={token}",
                        json={"target_laps": 2, "direction": "ccw", "strict_hold": False},
                    )
                    assert arm.status_code == 200 and arm.json()["ok"] is True

                    async with websockets.connect(
                        f"{ws_base}/ws/control?k={token}", ssl=ca_ctx
                    ) as ws:
                        for i in range(4):
                            await ws.send(
                                json.dumps({"type": "heartbeat", "ts": time.monotonic() * 1000.0})
                            )
                            _ = json.loads(await ws.recv())
                            if i == 1:
                                s_resp = await aclient.get(
                                    f"{base_url}/api/settings/schema?k={token}"
                                )
                                v_resp = await aclient.get(f"{base_url}/api/vlm/history?k={token}")
                                assert s_resp.status_code == 200
                                assert v_resp.status_code == 200
                            await asyncio.sleep(0.08)

                        with probe.lock:
                            assert probe.safety_msgs[-1].mode == "AUTONOMOUS"

                    # Abrupt WS disconnect -> ESTOP < 0.5 s
                    disc_t = time.monotonic()
                    estop_ok = False
                    while time.monotonic() < disc_t + 0.50:
                        with probe.lock:
                            if (
                                probe.safety_msgs
                                and probe.safety_msgs[-1].estop_latched
                                and probe.mission_msgs
                                and probe.mission_msgs[-1].outer_mode == "ESTOP"
                                and probe.cmd_safe
                                and abs(probe.cmd_safe[-1][1]) < 1e-6
                                and abs(probe.cmd_safe[-1][2]) < 1e-6
                            ):
                                estop_ok = True
                                break
                        await asyncio.sleep(0.02)
                    assert estop_ok, "AUTONOMOUS WS disconnect failed to latch ESTOP < 0.5 s"

                    rst = await aclient.post(
                        f"{base_url}/api/reset_estop?k={token}",
                        json={"reason": "e2e_disconnect_recovery"},
                    )
                    assert rst.status_code == 200 and rst.json()["ok"] is True
                    r_deadline = time.monotonic() + 3.0
                    while time.monotonic() < r_deadline:
                        with probe.lock:
                            if (
                                not probe.safety_msgs[-1].estop_latched
                                and probe.mission_msgs[-1].outer_mode == "IDLE"
                            ):
                                break
                        await asyncio.sleep(0.05)
                    with probe.lock:
                        assert probe.mission_msgs[-1].outer_mode == "IDLE"

                    # 3. POST /api/estop while armed -> ESTOP -> reset_estop
                    arm2 = await aclient.post(
                        f"{base_url}/api/mission/arm?k={token}",
                        json={"target_laps": 2, "direction": "ccw", "strict_hold": False},
                    )
                    assert arm2.status_code == 200 and arm2.json()["ok"] is True
                    async with websockets.connect(
                        f"{ws_base}/ws/control?k={token}", ssl=ca_ctx
                    ) as ws:
                        await ws.send(
                            json.dumps({"type": "heartbeat", "ts": time.monotonic() * 1000.0})
                        )
                        _ = json.loads(await ws.recv())
                        es = await aclient.post(f"{base_url}/api/estop?k={token}", json={})
                        assert es.status_code == 200
                        e_deadline = time.monotonic() + 1.5
                        while time.monotonic() < e_deadline:
                            with probe.lock:
                                if (
                                    probe.safety_msgs[-1].estop_latched
                                    and probe.mission_msgs[-1].outer_mode == "ESTOP"
                                ):
                                    break
                            await asyncio.sleep(0.03)
                        with probe.lock:
                            assert probe.safety_msgs[-1].estop_latched is True
                            assert probe.mission_msgs[-1].outer_mode == "ESTOP"
                    rst2 = await aclient.post(
                        f"{base_url}/api/reset_estop?k={token}",
                        json={"reason": "e2e_button_recovery"},
                    )
                    assert rst2.status_code == 200 and rst2.json()["ok"] is True

            asyncio.run(_test_safety_seams())

            # ------------------------------------------------------------
            # Clean stack restart at default CCW spawn (-0.60, -0.55, 0.0)
            # ------------------------------------------------------------
            _stop_stack_and_assert_no_orphans(client, base_url, token, pgid1)
            active_pgids.remove(pgid1)
            probe.reset_counters()

            start_ccw = client.post(
                f"{base_url}/api/stack/start?k={token}",
                json={"launch_cmd": base_launch_ccw, "skip_preflight": True},
            )
            assert start_ccw.status_code == 200, start_ccw.text
            pgid2 = os.getpgid(int(start_ccw.json()["pid"]))
            active_pgids.append(pgid2)
            _wait_stack_ready(probe, timeout_sec=50.0)

            # Configure VLM fake endpoint and unpause for (f-2) during CCW run
            assert (
                client.post(
                    f"{base_url}/api/vlm/params?k={token}",
                    json={
                        "api_base_url": fake_vlm.base_url,
                        "interval_sec": 0.4,
                        "paused": False,
                    },
                ).json()["ok"]
                is True
            )

            paused_at_unload: list[bool] = []

            def _capture_paused_before_unload() -> None:
                time.sleep(0.05)  # allow /parameter_events delivery to probe thread
                with probe.lock:
                    paused_at_unload.append(
                        bool(probe.vlm_paused_events and probe.vlm_paused_events[-1][1] is True)
                    )

            fake_vlm.on_unload_cb = _capture_paused_before_unload
            vlm_unloaded = False

            async def _vlm_check_during_ccw() -> None:
                nonlocal vlm_unloaded
                if vlm_unloaded:
                    return
                async with httpx.AsyncClient(verify=ca_ctx, timeout=3.0) as aclient:
                    hist = await aclient.get(f"{base_url}/api/vlm/history?k={token}")
                    items = hist.json().get("items", [])
                    if items:
                        assert items[0]["success"] is True
                        assert items[0]["response_text"] == "E2E 賽道走廊暢通"
                        unload_r = await aclient.post(f"{base_url}/api/vlm/unload?k={token}")
                        assert unload_r.status_code == 200 and unload_r.json()["ok"] is True
                        vlm_unloaded = True

            # ------------------------------------------------------------
            # (e-1) Blank-Map 2-Lap CCW + (f-2) VLM result & unload
            # ------------------------------------------------------------
            probe.start_run_capture()
            ccw_final = asyncio.run(
                _run_autonomous_lap_over_ws(
                    base_url,
                    ws_base,
                    token,
                    ca_ctx,
                    probe,
                    direction="ccw",
                    target_laps=2,
                    timeout_sec=110.0,
                    on_tick_cb=_vlm_check_during_ccw,
                )
            )
            ccw_truths, ccw_cmds = probe.stop_run_capture()
            assert ccw_final.outer_mode == "IDLE"
            assert ccw_final.completed_laps == 2
            assert ccw_final.stop_reason == "COMPLETED"
            _assert_lap_metrics(ccw_truths, ccw_cmds, "CCW-2lap")

            assert vlm_unloaded, "Expected VLM inference result and unload during CCW run"
            assert paused_at_unload == [True], "VLM must be paused BEFORE keep_alive=0 request"
            with fake_vlm.lock:
                assert fake_vlm.unload_requests == [
                    {"model": "qwen3-vl:2b-instruct-q8_0", "keep_alive": 0}
                ]

            # ------------------------------------------------------------
            # (e-2) Stop CCW stack (zero orphans) & run 2-Lap CW from (-0.50, 0.50, 0.0)
            # ------------------------------------------------------------
            _stop_stack_and_assert_no_orphans(client, base_url, token, pgid2)
            active_pgids.remove(pgid2)
            probe.reset_counters()

            start_cw = client.post(
                f"{base_url}/api/stack/start?k={token}",
                json={"launch_cmd": base_launch_cw, "skip_preflight": True},
            )
            assert start_cw.status_code == 200, start_cw.text
            pgid3 = os.getpgid(int(start_cw.json()["pid"]))
            active_pgids.append(pgid3)

            _wait_stack_ready(probe, require_vlm=False, timeout_sec=55.0)

            probe.start_run_capture()
            cw_final = asyncio.run(
                _run_autonomous_lap_over_ws(
                    base_url,
                    ws_base,
                    token,
                    ca_ctx,
                    probe,
                    direction="cw",
                    target_laps=2,
                    timeout_sec=110.0,
                )
            )
            cw_truths, cw_cmds = probe.stop_run_capture()
            assert cw_final.outer_mode == "IDLE"
            assert cw_final.completed_laps == 2
            assert cw_final.stop_reason == "COMPLETED"
            _assert_lap_metrics(cw_truths, cw_cmds, "CW-2lap")

            _stop_stack_and_assert_no_orphans(client, base_url, token, pgid3)
            active_pgids.remove(pgid3)

            # ------------------------------------------------------------
            # (e-3) L2 /perception/targets PINK -> L4 PARK_PINK -> IDLE (COMPLETED)
            # ------------------------------------------------------------
            probe.reset_counters()
            start_pink = client.post(
                f"{base_url}/api/stack/start?k={token}",
                json={"launch_cmd": base_launch_cw, "skip_preflight": True},
            )
            assert start_pink.status_code == 200, start_pink.text
            pgid4 = os.getpgid(int(start_pink.json()["pid"]))
            active_pgids.append(pgid4)

            _wait_stack_ready(probe, require_vlm=False, timeout_sec=55.0)

            async def _publish_pink_tick() -> None:
                probe.publish_pink_targets()

            probe.start_run_capture()
            pink_final = asyncio.run(
                _run_autonomous_lap_over_ws(
                    base_url,
                    ws_base,
                    token,
                    ca_ctx,
                    probe,
                    direction="ccw",
                    target_laps=1,
                    visual_events_enabled=True,
                    timeout_sec=110.0,
                    on_tick_cb=_publish_pink_tick,
                )
            )
            pink_truths, pink_cmds = probe.stop_run_capture()
            assert pink_final.outer_mode == "IDLE"
            assert pink_final.completed_laps == 1
            assert pink_final.stop_reason == "COMPLETED"
            with probe.lock:
                seen_states = list(probe.mission_inner_states)
            assert "PARK_PINK" in seen_states, f"Expected PARK_PINK in {seen_states}"
            assert "FINISH_STOP" not in seen_states, (
                f"Expected direct IDLE completion from PARK_PINK without FINISH_STOP: {seen_states}"
            )
            _assert_lap_metrics(pink_truths, pink_cmds, "PINK-1lap")

            _stop_stack_and_assert_no_orphans(client, base_url, token, pgid4)
            active_pgids.remove(pgid4)

        # Verify token never leaked into server logs
        for line in log_records:
            assert token not in line, f"Console token leaked to logs: {line}"
    except Exception:
        stack_log = var_dir / "logs" / "stack.log"
        if stack_log.is_file():
            tail = stack_log.read_text(encoding="utf-8", errors="replace").splitlines()[-150:]
            print("\n=== stack.log tail ===\n" + "\n".join(tail), flush=True)
        raise
    finally:
        for pgid in list(active_pgids):
            _force_kill_pgid(pgid)
        server.should_exit = True
        srv_thread.join(timeout=3.0)
        bridge.close()
        spin_stop.set()
        spin_thread.join(timeout=2.0)
        executor.shutdown()
        probe.destroy_node()
        bridge.node.destroy_node()
        rclpy.try_shutdown()
        stack_mgr.close()
        fake_vlm.stop()
        logging.getLogger().removeHandler(cap_handler)
        if prev_domain is None:
            os.environ.pop("ROS_DOMAIN_ID", None)
        else:
            os.environ["ROS_DOMAIN_ID"] = prev_domain
