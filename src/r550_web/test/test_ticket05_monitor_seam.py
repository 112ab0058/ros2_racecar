"""Black-box seam tests for Ticket 05: :9444 Telemetry Monitor, dual-port isolation, and host/ROS health."""

from __future__ import annotations

import ast
import base64
import importlib.util
from pathlib import Path
import sys
import types
from typing import Any

from fastapi.testclient import TestClient
import pytest


def _need_stub(mod_name: str) -> bool:
    return mod_name not in sys.modules and importlib.util.find_spec(mod_name) is None


def _install_host_stubs_if_needed() -> None:
    """Provide minimal stubs for POSIX/ROS2 modules when running host-side on Windows without ROS."""
    if _need_stub("pwd"):
        pwd_mod = types.ModuleType("pwd")
        pwd_mod.getpwuid = lambda _uid: types.SimpleNamespace(pw_name="r550")  # type: ignore[attr-defined]
        sys.modules["pwd"] = pwd_mod

    if _need_stub("rclpy"):
        rclpy_mod = types.ModuleType("rclpy")
        rclpy_exec_mod = types.ModuleType("rclpy.executors")
        rclpy_exec_mod.SingleThreadedExecutor = object  # type: ignore[attr-defined]
        rclpy_node_mod = types.ModuleType("rclpy.node")
        rclpy_node_mod.Node = object  # type: ignore[attr-defined]
        rclpy_qos_mod = types.ModuleType("rclpy.qos")

        class _QoSProfile:
            def __init__(self, **_kwargs: Any) -> None:
                pass

        class _EnumStub:
            KEEP_LAST = 1
            RELIABLE = 1
            TRANSIENT_LOCAL = 1

        rclpy_qos_mod.QoSProfile = _QoSProfile  # type: ignore[attr-defined]
        rclpy_qos_mod.HistoryPolicy = _EnumStub  # type: ignore[attr-defined]
        rclpy_qos_mod.ReliabilityPolicy = _EnumStub  # type: ignore[attr-defined]
        rclpy_qos_mod.DurabilityPolicy = _EnumStub  # type: ignore[attr-defined]
        sys.modules["rclpy"] = rclpy_mod
        sys.modules["rclpy.executors"] = rclpy_exec_mod
        sys.modules["rclpy.node"] = rclpy_node_mod
        sys.modules["rclpy.qos"] = rclpy_qos_mod

    if _need_stub("r550_msgs"):
        r550_msgs = types.ModuleType("r550_msgs")
        r550_msg = types.ModuleType("r550_msgs.msg")
        r550_srv = types.ModuleType("r550_msgs.srv")

        class _ResetEstop:
            class Request:
                def __init__(self, reason: str = "") -> None:
                    self.reason = reason

        class _SetMissionMode:
            class Request:
                def __init__(
                    self,
                    mode: str = "IDLE",
                    target_laps: int = 0,
                    direction: str = "auto",
                    visual_events_enabled: bool = False,
                ) -> None:
                    self.mode = mode
                    self.target_laps = target_laps
                    self.direction = direction
                    self.visual_events_enabled = visual_events_enabled

        for msg_name in ("MissionStatus", "SafetyHeartbeat", "SafetyStatus", "VlmResult"):
            setattr(r550_msg, msg_name, object)
        r550_srv.ResetEstop = _ResetEstop  # type: ignore[attr-defined]
        r550_srv.SetMissionMode = _SetMissionMode  # type: ignore[attr-defined]
        sys.modules["r550_msgs"] = r550_msgs
        sys.modules["r550_msgs.msg"] = r550_msg
        sys.modules["r550_msgs.srv"] = r550_srv

    if _need_stub("std_srvs"):
        std_srvs = types.ModuleType("std_srvs")
        std_srvs_srv = types.ModuleType("std_srvs.srv")

        class _Trigger:
            class Request:
                pass

        std_srvs_srv.Trigger = _Trigger  # type: ignore[attr-defined]
        sys.modules["std_srvs"] = std_srvs
        sys.modules["std_srvs.srv"] = std_srvs_srv

    if _need_stub("diagnostic_msgs"):
        diag_mod = types.ModuleType("diagnostic_msgs")
        diag_msg = types.ModuleType("diagnostic_msgs.msg")
        diag_msg.DiagnosticArray = object  # type: ignore[attr-defined]
        sys.modules["diagnostic_msgs"] = diag_mod
        sys.modules["diagnostic_msgs.msg"] = diag_msg

    for pkg_name, cls_names in (
        ("geometry_msgs", ("PoseStamped", "Twist")),
        ("nav_msgs", ("OccupancyGrid", "Odometry", "Path")),
        ("sensor_msgs", ("BatteryState", "CompressedImage", "LaserScan")),
    ):
        if _need_stub(pkg_name):
            pkg = types.ModuleType(pkg_name)
            msg_sub = types.ModuleType(f"{pkg_name}.msg")
            for cls_name in cls_names:
                setattr(msg_sub, cls_name, object)
            sys.modules[pkg_name] = pkg
            sys.modules[f"{pkg_name}.msg"] = msg_sub

    if _need_stub("tf2_ros"):
        tf2_mod = types.ModuleType("tf2_ros")

        class _Buffer:
            def lookup_transform(self, *_args: Any, **_kwargs: Any) -> Any:
                raise LookupError("no tf in host stub")

        class _TransformListener:
            def __init__(self, *_args: Any, **_kwargs: Any) -> None:
                pass

        tf2_mod.Buffer = _Buffer  # type: ignore[attr-defined]
        tf2_mod.TransformListener = _TransformListener  # type: ignore[attr-defined]
        sys.modules["tf2_ros"] = tf2_mod

    if _need_stub("ament_index_python"):
        ament_mod = types.ModuleType("ament_index_python")
        ament_pkgs = types.ModuleType("ament_index_python.packages")
        ament_pkgs.get_package_share_directory = lambda _pkg: ""  # type: ignore[attr-defined]
        ament_res = types.ModuleType("ament_index_python.resources")
        ament_res.get_resource = lambda _rtype, _pkg: ("", "")  # type: ignore[attr-defined]
        ament_res.get_resources = lambda _rtype: {}  # type: ignore[attr-defined]
        sys.modules["ament_index_python"] = ament_mod
        sys.modules["ament_index_python.packages"] = ament_pkgs
        sys.modules["ament_index_python.resources"] = ament_res

    if _need_stub("rcl_interfaces"):
        rcl_if = types.ModuleType("rcl_interfaces")
        rcl_if_msg = types.ModuleType("rcl_interfaces.msg")
        rcl_if_srv = types.ModuleType("rcl_interfaces.srv")
        for attr in ("Parameter", "ParameterType", "ParameterValue"):
            setattr(rcl_if_msg, attr, object)
        for attr in ("GetParameters", "SetParameters"):
            setattr(rcl_if_srv, attr, object)
        sys.modules["rcl_interfaces"] = rcl_if
        sys.modules["rcl_interfaces.msg"] = rcl_if_msg
        sys.modules["rcl_interfaces.srv"] = rcl_if_srv

    if _need_stub("uvicorn"):
        sys.modules["uvicorn"] = types.ModuleType("uvicorn")


_install_host_stubs_if_needed()

from r550_web.auth import ensure_token  # noqa: E402
from r550_web.certs import CertManager  # noqa: E402
from r550_web.host_metrics import (  # noqa: E402
    DEFAULT_HOST_METRICS_INTERVAL_SEC,
    DEFAULT_OLLAMA_URL,
    OLLAMA_PS_TIMEOUT_SEC,
    HostMetricsCollector,
    compute_cpu_percent,
    fetch_ollama_ps,
    parse_ollama_ps_payload,
    parse_proc_meminfo,
    parse_proc_stat_cpu_line,
    read_thermal_zones,
)
import r550_web.ros_bridge as ros_bridge_mod  # noqa: E402
from r550_web.ros_bridge import RosBridge  # noqa: E402
from r550_web.server import (  # noqa: E402
    DEFAULT_MONITOR_PORT,
    MONITOR_NAV_INTERVAL_SEC,
    MONITOR_STATUS_INTERVAL_SEC,
    _parse_args,
    create_app,
    create_monitor_app,
)
from r550_web.stack_manager import StackManager  # noqa: E402

WEB_PKG_ROOT = Path(__file__).resolve().parents[1]
WEB_SRC_DIR = WEB_PKG_ROOT / "r550_web"
STATIC_DIR = WEB_SRC_DIR / "static"


# ---------------------------------------------------------------------------
# Fake collaborators for FastAPI TestClient black-box seam
# ---------------------------------------------------------------------------


class _TrackingSupervisor:
    """Supervisor double that records every control/heartbeat/ESTOP mutation."""

    def __init__(self, initial_mode: str = "IDLE") -> None:
        self.mode = initial_mode
        self.strict_hold = False
        self.control_events: list[str] = []

    def snapshot(self) -> dict[str, Any]:
        return {
            "mode": self.mode,
            "strict_hold": self.strict_hold,
            "action": "stop",
            "vx": 0.0,
            "wz": 0.0,
            "speed": 0.15,
            "turn_radius": 0.5,
            "estop_reason": "",
            "connected": True,
        }

    def on_connect(self, conn_id: int, _now: float) -> None:
        self.control_events.append(f"on_connect:{conn_id}")

    def on_teleop(self, conn_id: int, *_args: Any, **_kwargs: Any) -> dict[str, Any]:
        self.control_events.append(f"on_teleop:{conn_id}")
        return self.snapshot()

    def on_heartbeat(self, conn_id: int, *_args: Any, **_kwargs: Any) -> dict[str, Any]:
        self.control_events.append(f"on_heartbeat:{conn_id}")
        return self.snapshot()

    def on_ping(self, conn_id: int, _now: float) -> dict[str, Any]:
        self.control_events.append(f"on_ping:{conn_id}")
        return self.snapshot()

    def on_stop(self, conn_id: int) -> dict[str, Any]:
        self.control_events.append(f"on_stop:{conn_id}")
        return self.snapshot()

    def on_disconnect(self, conn_id: int) -> tuple[str | None, dict[str, Any]]:
        self.control_events.append(f"on_disconnect:{conn_id}")
        return "ESTOP", self.snapshot()

    def arm_autonomous(self, _now: float, *, strict_hold: bool = False) -> tuple[bool, str]:
        self.control_events.append(f"arm_autonomous:{strict_hold}")
        self.mode = "AUTONOMOUS"
        self.strict_hold = strict_hold
        return True, "armed"

    def disarm_to_idle(self) -> dict[str, Any]:
        self.control_events.append("disarm_to_idle")
        self.mode = "IDLE"
        return self.snapshot()

    def trigger_estop(self, reason: str = "web_estop") -> dict[str, Any]:
        self.control_events.append(f"trigger_estop:{reason}")
        self.mode = "ESTOP"
        return self.snapshot()

    def reset_estop(self) -> dict[str, Any]:
        self.control_events.append("reset_estop")
        self.mode = "IDLE"
        return self.snapshot()


class _SharedRosBridge:
    """Shared RosBridge double used simultaneously by :9443 and :9444 apps."""

    def __init__(self, *, supervisor_mode: str = "AUTONOMOUS") -> None:
        self.node = object()
        self.supervisor = _TrackingSupervisor(initial_mode=supervisor_mode)
        self.control_ws_calls: list[str] = []
        self.map_rev = 3

    def get_status_snapshot(self) -> dict[str, Any]:
        return {
            "safety": {
                "mode": self.supervisor.mode,
                "commands_enabled": True,
                "estop_latched": self.supervisor.mode == "ESTOP",
                "block_reason": "",
            },
            "mission": {"inner_state": "FOLLOW_WALL", "target_laps": 2, "completed_laps": 1},
            "control": self.supervisor.snapshot(),
            "battery": {"voltage": 12.1, "percent": 82.0, "low_alert": False},
            "odom": {"x": 1.2, "y": -0.4, "yaw": 0.3, "vx": 0.25, "wz": 0.0},
        }

    def get_nav_snapshot(self, last_map_rev: int = -1) -> dict[str, Any]:
        map_payload = (
            {
                "rev": self.map_rev,
                "width": 2,
                "height": 2,
                "resolution": 0.05,
                "origin_x": -1.0,
                "origin_y": -1.0,
                "cells_b64": base64.b64encode(bytes([0, 128, 255, 0])).decode("ascii"),
            }
            if last_map_rev != self.map_rev
            else None
        )
        return {
            "type": "nav",
            "pose": {"frame": "map", "x": 1.2, "y": -0.4, "yaw": 0.3},
            "map": map_payload,
            "map_rev": self.map_rev,
            "scan": {"frame_id": "laser_link", "points": [[0.5, 0.0]]},
            "path": [[1.2, -0.4], [1.8, -0.4]],
            "rolling_goal": {"x": 1.8, "y": -0.4, "yaw": 0.0},
        }

    def get_vlm_history(self) -> tuple[int, list[dict[str, Any]]]:
        return 1, [{"seq": 1, "model": "qwen3.5:0.8b", "response_text": "clear corridor", "success": True}]

    def get_ros_health_snapshot(self) -> dict[str, Any]:
        return {
            "status": "OK",
            "node_count": 2,
            "nodes": ["/r550_base", "/r550_web_console"],
            "diagnostics": [
                {
                    "name": "r550_base: safety_gate",
                    "level": "OK",
                    "message": "ok",
                    "hardware_id": "c30d",
                    "values": {"battery_v": "12.1"},
                    "age_sec": 0.2,
                }
            ],
        }

    def handle_ws_teleop(self, *_args: Any, **_kwargs: Any) -> dict[str, Any]:
        self.control_ws_calls.append("teleop")
        return {}

    def handle_ws_heartbeat(self, *_args: Any, **_kwargs: Any) -> dict[str, Any]:
        self.control_ws_calls.append("heartbeat")
        return {}

    def handle_ws_ping(self, *_args: Any, **_kwargs: Any) -> dict[str, Any]:
        self.control_ws_calls.append("ping")
        return {}

    def handle_ws_stop(self, *_args: Any, **_kwargs: Any) -> dict[str, Any]:
        self.control_ws_calls.append("stop")
        return {}

    def handle_ws_disconnect(self, *_args: Any, **_kwargs: Any) -> None:
        self.control_ws_calls.append("disconnect")

    def trigger_estop(self, reason: str = "web_estop") -> dict[str, Any]:
        self.control_ws_calls.append(f"trigger_estop:{reason}")
        return self.supervisor.trigger_estop(reason)


class _DummySchemaRegistry:
    def enriched_schemas(self, _node: Any) -> list[dict[str, Any]]:
        return []

    def discover(self) -> list[dict[str, Any]]:
        return []


def _make_monitor_client(
    tmp_path: Path,
    *,
    bridge: _SharedRosBridge | None = None,
    host_metrics: HostMetricsCollector | None = None,
) -> tuple[TestClient, _SharedRosBridge]:
    var_dir = tmp_path / "var"
    ws_dir = tmp_path / "ws"
    var_dir.mkdir(parents=True, exist_ok=True)
    ws_dir.mkdir(parents=True, exist_ok=True)
    stack_mgr = StackManager(ws_dir=ws_dir, var_dir=var_dir, user="r550")
    shared_bridge = bridge or _SharedRosBridge()
    collector = host_metrics or HostMetricsCollector(
        proc_stat_path=tmp_path / "missing_stat",
        proc_meminfo_path=tmp_path / "missing_meminfo",
        thermal_dir=tmp_path / "missing_thermal",
        ollama_fetcher=lambda _url: {"reachable": False, "models": [], "model_count": 0},
    )
    app = create_monitor_app(
        stack_manager=stack_mgr,
        ros_bridge=shared_bridge,  # type: ignore[arg-type]
        host_metrics=collector,
    )
    return TestClient(app), shared_bridge


# ---------------------------------------------------------------------------
# AC 1: :9444 serves HTML, static JS, health, snapshot, map, WS WITHOUT token
# ---------------------------------------------------------------------------


def test_monitor_serves_http_and_ws_without_console_token(tmp_path: Path) -> None:
    client, _ = _make_monitor_client(tmp_path)

    resp_index = client.get("/")
    assert resp_index.status_code == 200
    assert "text/html" in resp_index.headers.get("content-type", "")
    assert "monitor.js" in resp_index.text
    assert resp_index.headers.get("cache-control") == "no-store"

    resp_js = client.get("/static/monitor.js")
    assert resp_js.status_code == 200
    assert "javascript" in resp_js.headers.get("content-type", "")

    resp_health = client.get("/api/health")
    assert resp_health.status_code == 200
    assert resp_health.json()["status"] == "ok"
    assert resp_health.json()["role"] == "monitor"
    assert "stack_running" in resp_health.json()

    resp_snap = client.get("/api/monitor/snapshot")
    assert resp_snap.status_code == 200
    snap = resp_snap.json()
    assert set(snap.keys()) >= {"status", "host", "ros_health"}
    assert snap["status"]["battery"]["voltage"] == pytest.approx(12.1)
    assert snap["ros_health"]["status"] == "OK"
    assert snap["ros_health"]["node_count"] == 2

    resp_map = client.get("/api/monitor/map")
    assert resp_map.status_code == 200
    nav = resp_map.json()
    assert nav["type"] == "nav"
    assert nav["map_rev"] == 3
    assert nav["map"]["width"] == 2
    assert nav["map"]["height"] == 2
    assert list(base64.b64decode(nav["map"]["cells_b64"])) == [0, 128, 255, 0]

    with client.websocket_connect("/ws/monitor") as ws:
        ws.send_json({"type": "subscribe", "streams": ["status", "map", "vlm"]})
        received_types: set[str] = set()
        for _ in range(5):
            msg = ws.receive_json()
            received_types.add(str(msg.get("type")))
            if {"status", "nav", "vlm"}.issubset(received_types):
                break
        assert {"status", "nav", "vlm"}.issubset(received_types)


# ---------------------------------------------------------------------------
# AC 2: :9444 exposes ZERO /ws/control and ZERO mutating/control REST routes
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("method", "path", "body"),
    [
        ("POST", "/api/safety/commands", {"enabled": True}),
        ("POST", "/api/mission/arm", {"target_laps": 1}),
        ("POST", "/api/mission/stop", {}),
        ("POST", "/api/stack/start", {"profile": "real"}),
        ("POST", "/api/stack/stop", {}),
        ("POST", "/api/estop", {}),
        ("POST", "/api/estop/reset", {"reason": "test"}),
        ("POST", "/api/settings/apply", {"node": "r550_base", "values": {}}),
        ("POST", "/api/settings/save", {"node": "r550_base", "values": {}}),
        ("POST", "/api/settings/reset", {"node": "r550_base"}),
        ("POST", "/api/vlm/params", {"model": "qwen3.5:0.8b"}),
        ("POST", "/api/vlm/unload", {}),
    ],
)
def test_monitor_rejects_all_mutating_and_control_routes(
    tmp_path: Path, method: str, path: str, body: dict[str, Any]
) -> None:
    client, _ = _make_monitor_client(tmp_path)
    resp = client.request(method, path, json=body)
    assert resp.status_code in (404, 405)


def test_monitor_has_no_ws_control_and_no_mutating_http_routes(tmp_path: Path) -> None:
    client, _ = _make_monitor_client(tmp_path)

    with pytest.raises(Exception):
        with client.websocket_connect("/ws/control"):
            pass

    app = client.app
    for route in app.routes:
        path = getattr(route, "path", "")
        assert path != "/ws/control"
        methods = getattr(route, "methods", set()) or set()
        assert not (methods & {"POST", "PUT", "PATCH", "DELETE"}), f"Unexpected mutating route: {path} {methods}"


# ---------------------------------------------------------------------------
# AC 3: Shared RosBridge & zero heartbeat / ESTOP interference
# ---------------------------------------------------------------------------


def test_monitor_clients_never_touch_control_supervisor_or_trigger_estop(tmp_path: Path) -> None:
    var_dir = tmp_path / "var"
    ws_dir = tmp_path / "ws"
    var_dir.mkdir(parents=True, exist_ok=True)
    ws_dir.mkdir(parents=True, exist_ok=True)

    token = ensure_token(var_dir / "certs")
    cert_mgr = CertManager(var_dir / "certs")
    stack_mgr = StackManager(ws_dir=ws_dir, var_dir=var_dir, user="r550")
    shared_bridge = _SharedRosBridge(supervisor_mode="AUTONOMOUS")

    console_app = create_app(
        token=token,
        cert_manager=cert_mgr,
        stack_manager=stack_mgr,
        schema_registry=_DummySchemaRegistry(),  # type: ignore[arg-type]
        ros_bridge=shared_bridge,  # type: ignore[arg-type]
    )
    monitor_app = create_monitor_app(
        stack_manager=stack_mgr,
        ros_bridge=shared_bridge,  # type: ignore[arg-type]
        host_metrics=HostMetricsCollector(
            proc_stat_path=tmp_path / "no_stat",
            proc_meminfo_path=tmp_path / "no_mem",
            thermal_dir=tmp_path / "no_therm",
            ollama_fetcher=lambda _u: {"reachable": False, "models": [], "model_count": 0},
        ),
    )

    console_client = TestClient(console_app)
    monitor_client = TestClient(monitor_app)

    # Open and close multiple :9444 HTTP & WS connections while :9443 is AUTONOMOUS
    for _ in range(3):
        assert monitor_client.get("/api/monitor/snapshot").status_code == 200
        assert monitor_client.get("/api/monitor/map").status_code == 200
        with monitor_client.websocket_connect("/ws/monitor") as ws1:
            with monitor_client.websocket_connect("/ws/monitor") as ws2:
                _ = ws1.receive_json()
                _ = ws2.receive_json()

    assert shared_bridge.supervisor.mode == "AUTONOMOUS"
    assert shared_bridge.supervisor.control_events == []
    assert shared_bridge.control_ws_calls == []

    # Verify :9443 still sees AUTONOMOUS (unperturbed by :9444 disconnects)
    status_9443 = console_client.get("/api/status", headers={"Authorization": f"Bearer {token}"})
    assert status_9443.status_code == 200
    assert status_9443.json()["safety"]["mode"] == "AUTONOMOUS"


# ---------------------------------------------------------------------------
# AC 4: host_metrics.py pure-core parsing & non-Linux / offline Ollama fallback
# ---------------------------------------------------------------------------


def test_parse_proc_meminfo_and_swap_with_and_without_memavailable() -> None:
    sample = "\n".join(
        [
            "MemTotal:        8192000 kB",
            "MemFree:         1024000 kB",
            "MemAvailable:    4096000 kB",
            "SwapTotal:       4096000 kB",
            "SwapFree:        3072000 kB",
        ]
    )
    parsed = parse_proc_meminfo(sample)
    assert parsed["total_mb"] == pytest.approx(8000.0)
    assert parsed["available_mb"] == pytest.approx(4000.0)
    assert parsed["used_mb"] == pytest.approx(4000.0)
    assert parsed["used_pct"] == pytest.approx(50.0)
    assert parsed["swap_total_mb"] == pytest.approx(4000.0)
    assert parsed["swap_used_mb"] == pytest.approx(1000.0)
    assert parsed["swap_pct"] == pytest.approx(25.0)

    fallback_sample = "\n".join(
        [
            "MemTotal:        4096000 kB",
            "MemFree:         1024000 kB",
            "Buffers:          512000 kB",
            "Cached:           512000 kB",
        ]
    )
    fb = parse_proc_meminfo(fallback_sample)
    assert fb["available_mb"] == pytest.approx(2000.0)
    assert fb["used_pct"] == pytest.approx(50.0)


def test_compute_cpu_percent_and_proc_stat_parsing() -> None:
    assert compute_cpu_percent(None, (100, 200)) is None
    assert compute_cpu_percent((100, 200), None) is None
    assert compute_cpu_percent((100, 200), (100, 200)) is None

    s1 = parse_proc_stat_cpu_line("cpu  100 0 50 800 50 0 0 0\n")
    s2 = parse_proc_stat_cpu_line("cpu  120 0 55 875 50 0 0 0\n")
    assert s1 == (850, 1000)
    assert s2 == (925, 1100)
    assert compute_cpu_percent(s1, s2) == pytest.approx(25.0)


def test_parse_ollama_ps_payload_and_offline_fallback() -> None:
    payload = {
        "models": [
            {
                "name": "qwen3.5:0.8b",
                "size": 1024 * 1024 * 800,
                "size_vram": 1024 * 1024 * 750,
                "expires_at": "2026-12-17T02:00:00Z",
            },
            {
                "name": "bad-bool-entry",
                "size": True,
                "size_vram": False,
            },
        ]
    }
    res = parse_ollama_ps_payload(payload)
    assert res["reachable"] is True
    assert res["model_count"] == 2
    assert res["total_size_mb"] == pytest.approx(800.0)
    assert res["total_vram_mb"] == pytest.approx(750.0)
    assert res["models"][0]["name"] == "qwen3.5:0.8b"
    assert res["models"][1]["size_mb"] == 0.0

    offline = fetch_ollama_ps("http://127.0.0.1:1", timeout_sec=0.05)
    assert offline["reachable"] is False
    assert offline["model_count"] == 0
    assert offline["models"] == []


def test_host_metrics_collector_procfs_sampling_and_non_linux_fallback(tmp_path: Path) -> None:
    # Missing files (Windows / non-Linux host): must not raise and returns safe defaults
    missing_collector = HostMetricsCollector(
        proc_stat_path=tmp_path / "no_stat",
        proc_meminfo_path=tmp_path / "no_meminfo",
        thermal_dir=tmp_path / "no_thermal",
        ollama_url="",
    )
    fallback = missing_collector.collect()
    assert fallback["cpu_pct"] is None
    assert fallback["memory"]["total_mb"] == 0.0
    assert fallback["thermals"] == []
    assert fallback["ollama"]["reachable"] is False

    # Synthetic Linux procfs + thermal_zone files
    stat_file = tmp_path / "stat"
    mem_file = tmp_path / "meminfo"
    therm_dir = tmp_path / "thermal"
    zone0 = therm_dir / "thermal_zone0"
    zone0.mkdir(parents=True)
    (zone0 / "type").write_text("CPU-therm\n", encoding="utf-8")
    (zone0 / "temp").write_text("48500\n", encoding="utf-8")
    mem_file.write_text("MemTotal: 2048000 kB\nMemAvailable: 1024000 kB\n", encoding="utf-8")
    stat_file.write_text("cpu  100 0 0 900 0\n", encoding="utf-8")

    collector = HostMetricsCollector(
        proc_stat_path=stat_file,
        proc_meminfo_path=mem_file,
        thermal_dir=therm_dir,
        min_interval_sec=60.0,
        ollama_fetcher=lambda _url: {"reachable": True, "models": [], "model_count": 0},
    )
    first = collector.collect(force=True)
    assert first["cpu_pct"] is None
    assert first["memory"]["used_pct"] == pytest.approx(50.0)
    assert first["thermals"] == [{"zone": "thermal_zone0", "type": "CPU-therm", "temp_c": 48.5}]

    stat_file.write_text("cpu  150 0 0 950 0\n", encoding="utf-8")
    cached = collector.collect(force=False)
    assert cached["cpu_pct"] is None  # still cached within min_interval_sec

    second = collector.collect(force=True)
    assert second["cpu_pct"] == pytest.approx(50.0)


# ---------------------------------------------------------------------------
# AC 5: Real RosBridge ROS health summary + 2D map snapshot via :9444
# ---------------------------------------------------------------------------


def test_real_ros_bridge_health_and_map_exposed_on_monitor_endpoints(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    class _FakeNode:
        def __init__(self, _name: str) -> None:
            pass

        def create_publisher(self, *_args: Any, **_kwargs: Any) -> Any:
            return types.SimpleNamespace(publish=lambda _msg: None)

        def create_subscription(self, *_args: Any, **_kwargs: Any) -> Any:
            return object()

        def create_timer(self, *_args: Any, **_kwargs: Any) -> Any:
            return object()

        def get_node_names_and_namespaces(self) -> list[tuple[str, str]]:
            return [("r550_base", "/"), ("slam_toolbox", "/nav")]

    class _FakeBuffer:
        def lookup_transform(self, *_args: Any, **_kwargs: Any) -> Any:
            raise LookupError("no tf in host stub")

    class _FakeTransformListener:
        def __init__(self, *_args: Any, **_kwargs: Any) -> None:
            pass

    class _FakeQoSProfile:
        def __init__(self, **_kwargs: Any) -> None:
            pass

    class _FakeEnum:
        KEEP_LAST = 1
        RELIABLE = 1
        TRANSIENT_LOCAL = 1

    monkeypatch.setattr(ros_bridge_mod, "Node", _FakeNode)
    monkeypatch.setattr(ros_bridge_mod, "QoSProfile", _FakeQoSProfile)
    monkeypatch.setattr(ros_bridge_mod, "HistoryPolicy", _FakeEnum)
    monkeypatch.setattr(ros_bridge_mod, "ReliabilityPolicy", _FakeEnum)
    monkeypatch.setattr(ros_bridge_mod, "DurabilityPolicy", _FakeEnum)
    monkeypatch.setattr(ros_bridge_mod, "DiagnosticArray", object)
    monkeypatch.setattr(ros_bridge_mod.tf2_ros, "Buffer", _FakeBuffer, raising=False)
    monkeypatch.setattr(ros_bridge_mod.tf2_ros, "TransformListener", _FakeTransformListener, raising=False)
    bridge = RosBridge()

    # Feed 2x2 OccupancyGrid
    grid_msg = types.SimpleNamespace(
        info=types.SimpleNamespace(
            width=2,
            height=2,
            resolution=0.05,
            origin=types.SimpleNamespace(position=types.SimpleNamespace(x=-0.5, y=-0.5)),
        ),
        data=[-1, 0, 65, 100],
    )
    bridge._on_map(grid_msg)  # type: ignore[arg-type]

    # Feed DiagnosticArray
    diag_msg = types.SimpleNamespace(
        status=[
            types.SimpleNamespace(
                level=b"\x01",
                name="r550_base: battery",
                message="low warning",
                hardware_id="c30d",
                values=[types.SimpleNamespace(key="voltage", value="10.8")],
            )
        ]
    )
    bridge._on_diagnostics(diag_msg)

    var_dir = tmp_path / "var"
    ws_dir = tmp_path / "ws"
    var_dir.mkdir(parents=True, exist_ok=True)
    ws_dir.mkdir(parents=True, exist_ok=True)
    app = create_monitor_app(
        stack_manager=StackManager(ws_dir=ws_dir, var_dir=var_dir, user="r550"),
        ros_bridge=bridge,
        host_metrics=HostMetricsCollector(
            proc_stat_path=tmp_path / "no_stat",
            proc_meminfo_path=tmp_path / "no_mem",
            thermal_dir=tmp_path / "no_therm",
            ollama_fetcher=lambda _u: {"reachable": False, "models": [], "model_count": 0},
        ),
    )
    client = TestClient(app)

    snap = client.get("/api/monitor/snapshot").json()
    assert snap["ros_health"]["status"] == "WARN"
    assert snap["ros_health"]["node_count"] == 2
    assert snap["ros_health"]["nodes"] == ["/nav/slam_toolbox", "/r550_base"]
    assert snap["ros_health"]["diagnostics"][0]["name"] == "r550_base: battery"

    map_resp = client.get("/api/monitor/map").json()
    assert map_resp["map_rev"] == 1
    assert list(base64.b64decode(map_resp["map"]["cells_b64"])) == [128, 0, 255, 255]


# ---------------------------------------------------------------------------
# AC 6: Dual-port launch/CLI configuration
# ---------------------------------------------------------------------------


def test_dual_port_cli_and_launch_configuration(monkeypatch: pytest.MonkeyPatch) -> None:
    assert DEFAULT_MONITOR_PORT == 9444

    monkeypatch.delenv("R550_MONITOR_PORT", raising=False)
    args_default, _ = _parse_args([])
    assert args_default.port == 9443
    assert args_default.monitor_port == 9444

    monkeypatch.setenv("R550_MONITOR_PORT", "9445")
    args_env, _ = _parse_args([])
    assert args_env.monitor_port == 9445

    args_cli, _ = _parse_args(["--monitor-port", "9555"])
    assert args_cli.monitor_port == 9555

    launch_text = (WEB_PKG_ROOT / "launch" / "web.launch.py").read_text(encoding="utf-8")
    assert '"monitor_port"' in launch_text
    assert 'default_value="9444"' in launch_text
    assert '"R550_MONITOR_PORT"' in launch_text


# ---------------------------------------------------------------------------
# AC 7: Coding-guide & glossary hygiene
# ---------------------------------------------------------------------------


def test_r550_web_hygiene_refs_glossary_and_import_boundaries() -> None:
    # Named constants must carry # Ref: annotations
    server_text = (WEB_SRC_DIR / "server.py").read_text(encoding="utf-8")
    metrics_text = (WEB_SRC_DIR / "host_metrics.py").read_text(encoding="utf-8")
    assert "# Ref: docs/REFERENCE.md#ENV-CONFIG" in server_text
    assert "# Ref: docs/REFERENCE.md#ENV-CONFIG" in metrics_text
    assert DEFAULT_HOST_METRICS_INTERVAL_SEC > 0
    assert DEFAULT_OLLAMA_URL.startswith("http")
    assert OLLAMA_PS_TIMEOUT_SEC > 0
    assert MONITOR_STATUS_INTERVAL_SEC > 0
    assert MONITOR_NAV_INTERVAL_SEC > 0

    # Avoid literal _Avoid_ strings in this test file so test_ticket04_console_seam's
    # package-wide glossary scan does not self-trigger on our assertion list.
    avoid_terms = (
        "\u7d71\u4e00\u63a7\u5236\u53f0",
        "\u7368\u7acb\u91cd\u8907\u8a02\u95b1\u4e4b\u7b2c\u4e8c\u6a4b\u63a5\u7a0b\u5e8f",
        "\u5177\u63a7\u8eca\u6b0a\u9650\u4e4b\u76e3\u63a7\u9801",
    )
    files_to_scan = [
        *WEB_SRC_DIR.glob("*.py"),
        *STATIC_DIR.glob("*"),
        *(WEB_PKG_ROOT / "launch").glob("*.py"),
    ]
    for fpath in files_to_scan:
        if not fpath.is_file():
            continue
        content = fpath.read_text(encoding="utf-8")
        for term in avoid_terms:
            assert term not in content, f"Forbidden _Avoid_ term {term!r} found in {fpath}"

    for py_file in WEB_SRC_DIR.glob("*.py"):
        tree = ast.parse(py_file.read_text(encoding="utf-8"), filename=str(py_file))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    assert alias.name not in ("cv_bridge", "gradio"), f"Forbidden import {alias.name} in {py_file}"
                    if alias.name.startswith("r550_"):
                        assert alias.name.startswith(("r550_web", "r550_msgs")), (
                            f"Cross-package internal import {alias.name} in {py_file}"
                        )
            elif isinstance(node, ast.ImportFrom) and node.module:
                assert not node.module.startswith(("cv_bridge", "gradio")), (
                    f"Forbidden import {node.module} in {py_file}"
                )
                if node.module.startswith("r550_"):
                    assert node.module.startswith(("r550_web", "r550_msgs")), (
                        f"Cross-package internal import {node.module} in {py_file}"
                    )


# ---------------------------------------------------------------------------
# Regression tests for /code-review fixes
# ---------------------------------------------------------------------------


def test_ollama_url_default_and_env_resolution(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Verify DEFAULT_OLLAMA_URL and OLLAMA_HOST normalization (0.0.0.0 -> 127.0.0.1)."""
    assert DEFAULT_OLLAMA_URL == "http://127.0.0.1:11434"

    monkeypatch.delenv("R550_OLLAMA_URL", raising=False)
    monkeypatch.delenv("OLLAMA_BASE_URL", raising=False)

    seen_urls: list[str] = []

    def _capture(url: str) -> dict[str, Any]:
        seen_urls.append(url)
        return {"reachable": False, "models": [], "model_count": 0}

    monkeypatch.setenv("OLLAMA_HOST", "0.0.0.0:11434")
    c1 = HostMetricsCollector(
        proc_stat_path=tmp_path / "no_stat",
        proc_meminfo_path=tmp_path / "no_mem",
        thermal_dir=tmp_path / "no_therm",
        ollama_fetcher=_capture,
    )
    c1.collect(force=True)
    assert seen_urls[-1] == "http://127.0.0.1:11434"

    monkeypatch.setenv("OLLAMA_HOST", "127.0.0.1:11435")
    c2 = HostMetricsCollector(
        proc_stat_path=tmp_path / "no_stat",
        proc_meminfo_path=tmp_path / "no_mem",
        thermal_dir=tmp_path / "no_therm",
        ollama_fetcher=_capture,
    )
    c2.collect(force=True)
    assert seen_urls[-1] == "http://127.0.0.1:11435"


def test_mission_arm_rejects_boolean_target_laps_with_400(tmp_path: Path) -> None:
    """POST /api/mission/arm must reject bool target_laps (e.g. true) with 400."""
    var_dir = tmp_path / "var"
    ws_dir = tmp_path / "ws"
    var_dir.mkdir(parents=True, exist_ok=True)
    ws_dir.mkdir(parents=True, exist_ok=True)
    token = ensure_token(var_dir / "auth_token")
    app = create_app(
        token=token,
        stack_manager=StackManager(ws_dir=ws_dir, var_dir=var_dir, user="r550"),
        ros_bridge=_SharedRosBridge(),  # type: ignore[arg-type]
        schema_registry=_DummySchemaRegistry(),  # type: ignore[arg-type]
        cert_manager=CertManager(var_dir / "certs"),
    )
    client = TestClient(app)

    resp = client.post(f"/api/mission/arm?k={token}", json={"target_laps": True})
    assert resp.status_code == 400
    assert resp.json()["error"] == "invalid_target_laps"
