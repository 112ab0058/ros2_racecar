"""Black-box HTTPS/WSS integration tests for r550_web server, dual-mode safety timeouts, and VLM proxy."""

from __future__ import annotations

import asyncio
import base64
from collections.abc import Iterator
from contextlib import contextmanager
import io
import json
from pathlib import Path
import socket
import ssl
import threading
import time

import httpx
from PIL import Image
import pytest
from geometry_msgs.msg import Twist
from r550_msgs.msg import MissionStatus, SafetyHeartbeat, SafetyStatus, VlmResult
from r550_msgs.srv import ResetEstop, SetMissionMode
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import BatteryState, CompressedImage
from std_srvs.srv import Trigger
import uvicorn
import websockets

from r550_web.auth import ensure_token
from r550_web.certs import CertManager
from r550_web.ros_bridge import RosBridge
from r550_web.schema_registry import SchemaRegistry
from r550_web.server import create_app
from r550_web.stack_manager import StackManager


def _free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def _make_jpeg_bytes() -> bytes:
    buf = io.BytesIO()
    Image.new("RGB", (16, 12), (200, 40, 40)).save(buf, format="JPEG")
    return buf.getvalue()


class _FakeRobotNode(Node):
    """Test harness ROS node simulating L1 safety, L4 mission, and VLM sidecar services."""

    def __init__(self) -> None:
        super().__init__("r550_web_test_harness")
        self.lock = threading.Lock()
        self.heartbeats: list[tuple[float, str, bool, str]] = []
        self.teleop_twists: list[tuple[float, float, float]] = []
        self.mode_requests: list[tuple[str, int, str, bool]] = []
        self.safety_resets: list[str] = []
        self.mission_resets: list[str] = []
        self.unload_calls = 0
        self.unload_online = True

        self.create_subscription(SafetyHeartbeat, "/safety/heartbeat", self._on_hb, 20)
        self.create_subscription(Twist, "/cmd_vel_teleop", self._on_twist, 20)

        self.safety_pub = self.create_publisher(SafetyStatus, "/safety/status", 10)
        self.mission_pub = self.create_publisher(MissionStatus, "/mission/status", 10)
        self.battery_pub = self.create_publisher(BatteryState, "/battery", 10)
        self.vlm_pub = self.create_publisher(VlmResult, "/vlm/result", 10)
        self.cam_pub = self.create_publisher(CompressedImage, "/camera/image/compressed", 10)

        self.create_service(SetMissionMode, "/mission/set_mode", self._on_set_mode)
        self.create_service(ResetEstop, "/safety/reset_estop", self._on_safety_reset)
        self.create_service(ResetEstop, "/mission/reset_estop", self._on_mission_reset)
        self.unload_srv = self.create_service(Trigger, "/vlm/unload_model", self._on_unload)

        # Fake target node parameter for settings apply
        self.declare_parameter("max_vx", 0.30)

    def _on_hb(self, msg: SafetyHeartbeat) -> None:
        with self.lock:
            self.heartbeats.append(
                (time.monotonic(), msg.mode, bool(msg.strict_hold), msg.source)
            )

    def _on_twist(self, msg: Twist) -> None:
        with self.lock:
            self.teleop_twists.append(
                (time.monotonic(), float(msg.linear.x), float(msg.angular.z))
            )

    def _on_set_mode(
        self, req: SetMissionMode.Request, resp: SetMissionMode.Response
    ) -> SetMissionMode.Response:
        with self.lock:
            self.mode_requests.append(
                (req.mode, int(req.target_laps), req.direction, bool(req.visual_events_enabled))
            )
        resp.success = True
        resp.message = f"set {req.mode}"
        return resp

    def _on_safety_reset(
        self, req: ResetEstop.Request, resp: ResetEstop.Response
    ) -> ResetEstop.Response:
        with self.lock:
            self.safety_resets.append(req.reason)
        resp.success = True
        resp.message = "safety reset"
        return resp

    def _on_mission_reset(
        self, req: ResetEstop.Request, resp: ResetEstop.Response
    ) -> ResetEstop.Response:
        with self.lock:
            self.mission_resets.append(req.reason)
        resp.success = True
        resp.message = "mission reset"
        return resp

    def _on_unload(self, _req: Trigger.Request, resp: Trigger.Response) -> Trigger.Response:
        with self.lock:
            self.unload_calls += 1
        resp.success = True
        resp.message = "paused and unloaded"
        return resp


@contextmanager
def _running_console(tmp_path: Path) -> Iterator[dict]:
    ws_dir = tmp_path / "ws"
    var_dir = tmp_path / "var"
    schema_dir = tmp_path / "schemas" / "fake_pkg"
    ws_dir.mkdir(parents=True)
    schema_dir.mkdir(parents=True)
    (schema_dir / "settings_schema.yaml").write_text(
        """
group_id: harness
title: "測試節點"
node: "/r550_web_test_harness"
preview_image_topic: "/camera/image/compressed"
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

    certs_dir = var_dir / "certs"
    token = ensure_token(certs_dir)
    cert_mgr = CertManager(
        certs_dir,
        dns_names=("localhost",),
        address_provider=lambda: ["127.0.0.1"],
    )
    stack_mgr = StackManager(ws_dir=ws_dir, var_dir=var_dir, sim_mode=True)
    schema_reg = SchemaRegistry(
        var_dir=var_dir,
        extra_dirs=[tmp_path / "schemas"],
        use_ament_index=False,
    )

    rclpy.init()
    harness = _FakeRobotNode()
    bridge = RosBridge(
        teleop_timeout_sec=0.20,
        auto_timeout_sec=0.35,
    )
    executor = SingleThreadedExecutor()
    executor.add_node(harness)
    executor.add_node(bridge.node)
    spin_stop = threading.Event()
    spin_thread = threading.Thread(
        target=lambda: _spin_loop(executor, spin_stop),
        daemon=True,
    )
    spin_thread.start()

    port = _free_port()
    app = create_app(
        token=token,
        cert_manager=cert_mgr,
        stack_manager=stack_mgr,
        schema_registry=schema_reg,
        ros_bridge=bridge,
    )
    config = uvicorn.Config(
        app,
        host="127.0.0.1",
        port=port,
        log_level="warning",
        ssl_keyfile=str(cert_mgr.server_key),
        ssl_certfile=str(cert_mgr.server_crt),
    )
    server = uvicorn.Server(config)
    srv_thread = threading.Thread(target=server.run, daemon=True)
    srv_thread.start()

    # Wait until /api/health responds over HTTPS using ca.crt
    base_url = f"https://127.0.0.1:{port}"
    ca_ctx = ssl.create_default_context(cafile=str(cert_mgr.ca_crt))
    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        try:
            r = httpx.get(f"{base_url}/api/health", verify=ca_ctx, timeout=0.5)
            if r.status_code == 200:
                break
        except Exception:
            time.sleep(0.05)
    else:
        raise RuntimeError("Uvicorn TLS server failed to start")

    try:
        yield {
            "base_url": base_url,
            "ws_url": f"wss://127.0.0.1:{port}",
            "token": token,
            "ca_crt": cert_mgr.ca_crt,
            "ca_ctx": ca_ctx,
            "harness": harness,
            "bridge": bridge,
            "var_dir": var_dir,
        }
    finally:
        server.should_exit = True
        srv_thread.join(timeout=3.0)
        bridge.close()
        spin_stop.set()
        spin_thread.join(timeout=2.0)
        executor.shutdown()
        bridge.node.destroy_node()
        harness.destroy_node()
        rclpy.try_shutdown()
        stack_mgr.close()


def _spin_loop(executor: SingleThreadedExecutor, stop_event: threading.Event) -> None:
    while not stop_event.is_set():
        executor.spin_once(timeout_sec=0.02)


def test_http_and_ws_auth_enforcement_and_ca_public_download(tmp_path: Path) -> None:
    with _running_console(tmp_path) as ctx:
        base = ctx["base_url"]
        ws_base = ctx["ws_url"]
        tok = ctx["token"]
        ca_crt = ctx["ca_crt"]
        ca_ctx = ctx["ca_ctx"]

        # Public endpoints work without token (even before trusting CA, /ca.crt can be fetched)
        ca_resp = httpx.get(f"{base}/ca.crt", verify=False, timeout=2.0)
        assert ca_resp.status_code == 200
        assert ca_resp.content == ca_crt.read_bytes()

        health_resp = httpx.get(f"{base}/api/health", verify=ca_ctx, timeout=2.0)
        assert health_resp.status_code == 200
        assert tok not in health_resp.text

        # Root / without valid token serves minimal token-entry HTML form (zero secrets)
        for root_url in (f"{base}/", f"{base}/?k=wrong_token"):
            r_root = httpx.get(root_url, verify=ca_ctx, timeout=2.0)
            assert r_root.status_code == 200
            assert "text/html" in r_root.headers.get("content-type", "")
            assert "<form" in r_root.text
            assert 'name="k"' in r_root.text
            assert tok not in r_root.text

        # Static assets load without token (zero secrets/control capability)
        for static_path in ("/static/app.js", "/static/styles.css"):
            r_static = httpx.get(f"{base}{static_path}", verify=ca_ctx, timeout=2.0)
            assert r_static.status_code == 200
            assert tok not in r_static.text

        # Protected API endpoints reject missing or wrong token
        for method, path in (
            ("GET", "/api/status"),
            ("GET", "/api/settings/schema"),
            ("POST", "/api/estop"),
        ):
            r_missing = httpx.request(method, f"{base}{path}", verify=ca_ctx, timeout=2.0)
            assert r_missing.status_code in (401, 403)
            r_bad = httpx.request(
                method, f"{base}{path}?k=wrong_token", verify=ca_ctx, timeout=2.0
            )
            assert r_bad.status_code in (401, 403)

        # Valid token serves full console on / and succeeds on APIs
        ok_root = httpx.get(f"{base}/?k={tok}", verify=ca_ctx, timeout=2.0)
        assert ok_root.status_code == 200
        assert "/static/app.js" in ok_root.text
        ok_resp = httpx.get(f"{base}/api/status?k={tok}", verify=ca_ctx, timeout=2.0)
        assert ok_resp.status_code == 200

        # WebSocket rejects bad token
        async def _ws_reject() -> None:
            with pytest.raises(Exception):
                async with websockets.connect(f"{ws_base}/ws/control?k=bad", ssl=ca_ctx):
                    pass

        asyncio.run(_ws_reject())


def test_dual_mode_teleop_and_autonomous_safety_timeouts(tmp_path: Path) -> None:
    with _running_console(tmp_path) as ctx:
        base = ctx["base_url"]
        ws_base = ctx["ws_url"]
        tok = ctx["token"]
        ca_ctx = ctx["ca_ctx"]
        harness: _FakeRobotNode = ctx["harness"]

        async def _run() -> None:
            # 1) TELEOP strict dead-man: holds then stops sending -> zeroed < 0.35 s
            async with websockets.connect(f"{ws_base}/ws/control?k={tok}", ssl=ca_ctx) as ws:
                last_ping_t = time.monotonic()
                for _ in range(4):
                    last_ping_t = time.monotonic()
                    await ws.send(
                        json.dumps(
                            {
                                "type": "teleop",
                                "action": "straight",
                                "speed": 0.12,
                                "ts": last_ping_t * 1000.0,
                            }
                        )
                    )
                    pong = json.loads(await ws.recv())
                    assert pong["type"] == "pong"
                    await asyncio.sleep(0.08)

                with harness.lock:
                    assert any(vx > 0.11 for _, vx, _ in harness.teleop_twists)
                    assert any(
                        m == "TELEOP" and strict for _, m, strict, _ in harness.heartbeats
                    )

                # Stop sending pings while keeping socket open -> dead-man timeout (< 0.35 s)
                deadline = last_ping_t + 0.34
                zero_twists = []
                while time.monotonic() < deadline:
                    with harness.lock:
                        zero_twists = [
                            (t, vx, wz)
                            for (t, vx, wz) in harness.teleop_twists
                            if t > last_ping_t and abs(vx) < 1e-6 and abs(wz) < 1e-6
                        ]
                        if zero_twists and harness.heartbeats[-1][1] == "IDLE":
                            break
                    await asyncio.sleep(0.02)
                with harness.lock:
                    assert zero_twists, "Expected zero Twist published after teleop timeout"
                    assert (zero_twists[0][0] - last_ping_t) < 0.35
                    assert harness.teleop_twists[-1][1] == pytest.approx(0.0)
                    assert harness.teleop_twists[-1][2] == pytest.approx(0.0)
                    assert harness.heartbeats[-1][1] == "IDLE"

            # 2) AUTONOMOUS mode: free tab switching + < 0.5 s disconnect ESTOP
            async with httpx.AsyncClient(verify=ca_ctx, timeout=2.0) as client:
                arm_r = await client.post(
                    f"{base}/api/mission/arm?k={tok}",
                    json={"target_laps": 2, "direction": "ccw", "strict_hold": False},
                )
                assert arm_r.status_code == 200
                assert arm_r.json()["ok"] is True

            async with websockets.connect(f"{ws_base}/ws/control?k={tok}", ssl=ca_ctx) as ws:
                for i in range(5):
                    await ws.send(
                        json.dumps({"type": "heartbeat", "ts": time.monotonic() * 1000.0})
                    )
                    _ = json.loads(await ws.recv())
                    if i == 2:
                        # Simulate switching to Settings & VLM tabs while AUTONOMOUS is running
                        async with httpx.AsyncClient(verify=ca_ctx, timeout=2.0) as client:
                            s_r = await client.get(f"{base}/api/settings/schema?k={tok}")
                            assert s_r.status_code == 200
                            a_r = await client.post(
                                f"{base}/api/settings/apply?k={tok}",
                                json={"node": "/r550_web_test_harness", "values": {"max_vx": 0.25}},
                            )
                            assert a_r.status_code == 200
                            assert harness.get_parameter("max_vx").value == pytest.approx(0.25)
                    await asyncio.sleep(0.08)

                with harness.lock:
                    auto_hbs = [
                        (m, strict)
                        for (_, m, strict, _) in harness.heartbeats
                        if m == "AUTONOMOUS"
                    ]
                    assert auto_hbs and auto_hbs[-1] == ("AUTONOMOUS", False)

            # Socket closed abruptly while AUTONOMOUS -> must trigger ESTOP within < 0.5 s
            disc_t = time.monotonic()
            estop_hbs = []
            while time.monotonic() < disc_t + 0.48:
                with harness.lock:
                    estop_hbs = [
                        (t, m) for (t, m, _, _) in harness.heartbeats if t >= disc_t and m == "ESTOP"
                    ]
                    if estop_hbs and any(m == "ESTOP" for m, _, _, _ in harness.mode_requests):
                        break
                await asyncio.sleep(0.02)
            with harness.lock:
                assert estop_hbs, "Expected ESTOP heartbeat on AUTONOMOUS disconnect"
                assert (estop_hbs[0][0] - disc_t) < 0.50
                assert any(m == "ESTOP" for m, _, _, _ in harness.mode_requests)

            # Reset ESTOP clears both safety & mission
            async with httpx.AsyncClient(verify=ca_ctx, timeout=2.0) as client:
                rst = await client.post(
                    f"{base}/api/reset_estop?k={tok}",
                    json={"reason": "operator_reset"},
                )
                assert rst.status_code == 200
                assert rst.json()["ok"] is True
                with harness.lock:
                    assert harness.safety_resets
                    assert harness.mission_resets

        asyncio.run(_run())


def test_bare_ping_and_heartbeat_never_keep_teleop_or_strict_hold_alive(tmp_path: Path) -> None:
    with _running_console(tmp_path) as ctx:
        base = ctx["base_url"]
        ws_base = ctx["ws_url"]
        tok = ctx["token"]
        ca_ctx = ctx["ca_ctx"]
        harness: _FakeRobotNode = ctx["harness"]

        async def _run() -> None:
            async with websockets.connect(f"{ws_base}/ws/control?k={tok}", ssl=ca_ctx) as ws:
                # 1) TELEOP via {type: "teleop", vx, wz}, then keep WS open sending bare ping & heartbeat
                await ws.send(
                    json.dumps({"type": "teleop", "vx": 0.12, "wz": 0.0, "ts": time.monotonic() * 1000.0})
                )
                pong = json.loads(await ws.recv())
                assert pong["type"] == "pong"
                assert pong["control"]["mode"] == "TELEOP"

                # Explicit {type: "heartbeat", holding: true} refreshes TELEOP hold
                await asyncio.sleep(0.08)
                await ws.send(
                    json.dumps({"type": "heartbeat", "holding": True, "ts": time.monotonic() * 1000.0})
                )
                pong_hold = json.loads(await ws.recv())
                assert pong_hold["control"]["mode"] == "TELEOP"
                last_hold_t = time.monotonic()

                # Now send ONLY bare ping/heartbeat (no holding: true) while WS stays open
                deadline = last_hold_t + 0.34
                timed_out = False
                while time.monotonic() < deadline:
                    for bare in ({"type": "ping"}, {"type": "heartbeat"}):
                        await ws.send(json.dumps({**bare, "ts": time.monotonic() * 1000.0}))
                        p = json.loads(await ws.recv())
                        assert p["type"] == "pong"
                    with harness.lock:
                        if harness.heartbeats and harness.heartbeats[-1][1] == "IDLE":
                            if any(
                                t > last_hold_t and abs(vx) < 1e-6 and abs(wz) < 1e-6
                                for t, vx, wz in harness.teleop_twists
                            ):
                                timed_out = True
                                break
                    await asyncio.sleep(0.04)
                assert timed_out, "Bare ping/heartbeat must NEVER keep TELEOP alive past 0.35 s"

                # Immediate stop via {type: "stop"}
                await ws.send(json.dumps({"type": "teleop", "vx": 0.10, "wz": 0.0, "ts": time.monotonic() * 1000.0}))
                assert json.loads(await ws.recv())["control"]["mode"] == "TELEOP"
                await ws.send(json.dumps({"type": "stop", "ts": time.monotonic() * 1000.0}))
                stop_pong = json.loads(await ws.recv())
                assert stop_pong["control"]["mode"] == "IDLE"
                assert stop_pong["control"]["vx"] == pytest.approx(0.0)

                # 2) AUTONOMOUS with strict_hold=True: holding: true keeps alive, bare ping/heartbeat does NOT
                async with httpx.AsyncClient(verify=ca_ctx, timeout=2.0) as client:
                    arm_r = await client.post(
                        f"{base}/api/mission/arm?k={tok}",
                        json={"target_laps": 1, "direction": "ccw", "strict_hold": True},
                    )
                    assert arm_r.status_code == 200 and arm_r.json()["ok"] is True

                for _ in range(4):
                    await ws.send(
                        json.dumps({"type": "heartbeat", "holding": True, "ts": time.monotonic() * 1000.0})
                    )
                    p = json.loads(await ws.recv())
                    assert p["control"]["mode"] == "AUTONOMOUS"
                    await asyncio.sleep(0.07)

                strict_released_t = time.monotonic()
                strict_stopped = False
                while time.monotonic() < strict_released_t + 0.34:
                    for bare in ({"type": "ping"}, {"type": "heartbeat"}):
                        await ws.send(json.dumps({**bare, "ts": time.monotonic() * 1000.0}))
                        _ = json.loads(await ws.recv())
                    with harness.lock:
                        if any(
                            t > strict_released_t and m in ("ESTOP", "IDLE")
                            for t, m, _, _ in harness.heartbeats
                        ):
                            strict_stopped = True
                            break
                    await asyncio.sleep(0.04)
                assert strict_stopped, (
                    "Bare ping/heartbeat must NEVER keep strict_hold=True AUTONOMOUS alive"
                )

        asyncio.run(_run())


def test_settings_reset_restores_live_node_defaults_via_http(tmp_path: Path) -> None:
    with _running_console(tmp_path) as ctx:
        base = ctx["base_url"]
        tok = ctx["token"]
        ca_ctx = ctx["ca_ctx"]
        harness: _FakeRobotNode = ctx["harness"]

        assert harness.get_parameter("max_vx").value == pytest.approx(0.30)
        save_r = httpx.post(
            f"{base}/api/settings/save?k={tok}",
            json={"node": "/r550_web_test_harness", "values": {"max_vx": 0.18}},
            verify=ca_ctx,
            timeout=3.0,
        )
        assert save_r.status_code == 200 and save_r.json()["ok"] is True
        assert harness.get_parameter("max_vx").value == pytest.approx(0.18)

        reset_r = httpx.post(
            f"{base}/api/settings/reset?k={tok}",
            json={"node": "/r550_web_test_harness"},
            verify=ca_ctx,
            timeout=3.0,
        )
        assert reset_r.status_code == 200 and reset_r.json()["ok"] is True
        assert harness.get_parameter("max_vx").value == pytest.approx(0.30)


def test_vlm_proxy_and_on_demand_camera_telemetry(tmp_path: Path) -> None:
    with _running_console(tmp_path) as ctx:
        base = ctx["base_url"]
        ws_base = ctx["ws_url"]
        tok = ctx["token"]
        ca_ctx = ctx["ca_ctx"]
        harness: _FakeRobotNode = ctx["harness"]

        jpeg_bytes = _make_jpeg_bytes()

        # Publish VlmResult
        vlm_msg = VlmResult()
        vlm_msg.prompt = "Describe track"
        vlm_msg.language = "Chinese - Traditional Chinese"
        vlm_msg.model = "qwen3-vl:2b-instruct-q8_0"
        vlm_msg.response_text = "前方為賽道直道"
        vlm_msg.latency_sec = 0.42
        vlm_msg.success = True
        vlm_msg.image = CompressedImage(format="jpeg", data=list(jpeg_bytes))
        harness.vlm_pub.publish(vlm_msg)

        deadline = time.monotonic() + 2.0
        hist = []
        while time.monotonic() < deadline:
            r = httpx.get(f"{base}/api/vlm/history?k={tok}", verify=ca_ctx, timeout=2.0)
            assert r.status_code == 200
            hist = r.json()["items"]
            if hist:
                break
            time.sleep(0.05)
        assert len(hist) == 1
        assert hist[0]["response_text"] == "前方為賽道直道"
        assert hist[0]["image_b64"].startswith("data:image/jpeg;base64,")

        # Unload model calls /vlm/unload_model
        u_r = httpx.post(f"{base}/api/vlm/unload?k={tok}", verify=ca_ctx, timeout=2.0)
        assert u_r.status_code == 200
        assert u_r.json()["ok"] is True
        assert harness.unload_calls == 1

        # Even if /vlm/unload_model goes offline, API degrades gracefully (never crashes)
        harness.destroy_service(harness.unload_srv)
        u_offline = httpx.post(f"{base}/api/vlm/unload?k={tok}", verify=ca_ctx, timeout=3.0)
        assert u_offline.status_code == 200
        assert u_offline.json()["ok"] is False

        # On-demand camera subscription via /ws/telemetry
        async def _telemetry() -> None:
            async with websockets.connect(f"{ws_base}/ws/telemetry?k={tok}", ssl=ca_ctx) as ws:
                await ws.send(
                    json.dumps(
                        {
                            "type": "subscribe",
                            "streams": ["status", "camera"],
                            "image_topic": "/camera/image/compressed",
                            "image_fps": 10.0,
                        }
                    )
                )
                await asyncio.sleep(0.1)
                cam_msg = CompressedImage(format="jpeg", data=list(jpeg_bytes))
                harness.cam_pub.publish(cam_msg)

                saw_image = False
                end = time.monotonic() + 2.5
                while time.monotonic() < end:
                    raw = await asyncio.wait_for(ws.recv(), timeout=1.0)
                    frame = json.loads(raw)
                    if frame.get("type") == "image":
                        saw_image = True
                        assert frame["topic"] == "/camera/image/compressed"
                        raw_decoded = base64.b64decode(frame["data_b64"])
                        assert raw_decoded == jpeg_bytes
                        break
                    harness.cam_pub.publish(cam_msg)
                assert saw_image is True

        asyncio.run(_telemetry())
