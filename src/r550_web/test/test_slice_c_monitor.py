"""Independent black-box seam tests for Slice C: :9444 responsive UI, camera preview, and stack.log viewer."""

from __future__ import annotations

import importlib.util
from pathlib import Path
import re
import sys
import time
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

from r550_web.host_metrics import HostMetricsCollector  # noqa: E402
from r550_web.server import (  # noqa: E402
    MONITOR_ALLOWED_IMAGE_TOPICS,
    create_monitor_app,
)
from r550_web.stack_manager import (  # noqa: E402
    DEFAULT_LOG_TAIL_LINES,
    MAX_LOG_TAIL_LINES,
    StackManager,
)

WEB_PKG_ROOT = Path(__file__).resolve().parents[1]
STATIC_DIR = WEB_PKG_ROOT / "r550_web" / "static"


class _SpySupervisor:
    """Tracks every call that would perturb control/heartbeat/ESTOP state."""

    def __init__(self, initial_mode: str = "AUTONOMOUS") -> None:
        self.mode = initial_mode
        self.events: list[str] = []

    def snapshot(self) -> dict[str, Any]:
        return {
            "mode": self.mode,
            "strict_hold": False,
            "action": "stop",
            "vx": 0.0,
            "wz": 0.0,
            "speed": 0.15,
            "turn_radius": 0.5,
            "estop_reason": "",
            "connected": True,
        }

    def __getattr__(self, name: str) -> Any:
        def _recorder(*args: Any, **kwargs: Any) -> Any:
            self.events.append(f"{name}:{args}:{kwargs}")
            return self.snapshot()

        return _recorder


class _SpyMonitorBridge:
    """RosBridge double that records image watch register/unregister calls and serves frames."""

    def __init__(self) -> None:
        self.supervisor = _SpySupervisor("AUTONOMOUS")
        self.watch_events: list[tuple[str, str]] = []
        self.active_watches: dict[str, int] = {}
        self.frames: dict[str, dict[str, Any]] = {
            "/camera/image/compressed": {
                "type": "image",
                "topic": "/camera/image/compressed",
                "seq": 1,
                "format": "jpeg",
                "data_b64": "AAAA",
            },
            "/hsv/debug/compressed": {
                "type": "image",
                "topic": "/hsv/debug/compressed",
                "seq": 2,
                "format": "jpeg",
                "data_b64": "BBBB",
            },
            "/forbidden/raw_topic": {
                "type": "image",
                "topic": "/forbidden/raw_topic",
                "seq": 99,
                "format": "jpeg",
                "data_b64": "XXXX",
            },
        }

    def register_image_watch(self, topic: str) -> None:
        self.watch_events.append(("register", topic))
        self.active_watches[topic] = self.active_watches.get(topic, 0) + 1

    def unregister_image_watch(self, topic: str) -> None:
        self.watch_events.append(("unregister", topic))
        count = self.active_watches.get(topic, 0) - 1
        if count <= 0:
            self.active_watches.pop(topic, None)
        else:
            self.active_watches[topic] = count

    def get_latest_image(self, topic: str, last_seq: int = 0) -> dict[str, Any] | None:
        frame = self.frames.get(topic)
        if frame is None or frame["seq"] <= last_seq:
            return None
        return dict(frame)

    def get_status_snapshot(self) -> dict[str, Any]:
        return {
            "safety": {"mode": self.supervisor.mode, "commands_enabled": True, "estop_latched": False},
            "mission": {"mode": "LAP", "inner_state": "FOLLOW_WALL"},
            "control": self.supervisor.snapshot(),
        }

    def get_nav_snapshot(self, last_map_rev: int = -1) -> dict[str, Any]:
        return {"type": "nav", "map_rev": 1, "map": None if last_map_rev == 1 else None}

    def get_vlm_history(self) -> tuple[int, list[dict[str, Any]]]:
        return 0, []

    def get_ros_health_snapshot(self) -> dict[str, Any]:
        return {"status": "OK", "node_count": 0, "nodes": [], "diagnostics": []}


def _make_monitor(
    tmp_path: Path,
) -> tuple[TestClient, StackManager, _SpyMonitorBridge]:
    var_dir = tmp_path / "var"
    ws_dir = tmp_path / "ws"
    var_dir.mkdir(parents=True, exist_ok=True)
    ws_dir.mkdir(parents=True, exist_ok=True)
    stack_mgr = StackManager(ws_dir=ws_dir, var_dir=var_dir, user="r550")
    bridge = _SpyMonitorBridge()
    collector = HostMetricsCollector(
        proc_stat_path=tmp_path / "no_stat",
        proc_meminfo_path=tmp_path / "no_meminfo",
        thermal_dir=tmp_path / "no_thermal",
        ollama_fetcher=lambda _url: {"reachable": False, "models": [], "model_count": 0},
    )
    app = create_monitor_app(
        stack_manager=stack_mgr,
        ros_bridge=bridge,  # type: ignore[arg-type]
        host_metrics=collector,
    )
    return TestClient(app), stack_mgr, bridge


# ---------------------------------------------------------------------------
# 1. StackManager.read_stack_log_tail()
# ---------------------------------------------------------------------------


def test_read_stack_log_tail_missing_file_returns_empty_without_raising(tmp_path: Path) -> None:
    mgr = StackManager(ws_dir=tmp_path / "ws", var_dir=tmp_path / "var", user="r550")
    res = mgr.read_stack_log_tail()
    assert res["exists"] is False
    assert res["lines"] == []
    assert res["text"] == ""
    assert res["size_bytes"] == 0
    assert res["mtime"] is None


def test_read_stack_log_tail_truncates_lines_and_drops_partial_leading_line(tmp_path: Path) -> None:
    mgr = StackManager(ws_dir=tmp_path / "ws", var_dir=tmp_path / "var", user="r550")
    log_path = mgr.var_dir / "logs" / "stack.log"
    all_lines = [f"line-{i:03d}-payload-abcdef" for i in range(1, 41)]
    log_path.write_text("\n".join(all_lines) + "\n", encoding="utf-8")

    # Small byte budget forces a mid-line seek; partial leading line must be dropped.
    res = mgr.read_stack_log_tail(max_lines=5, max_bytes=130)
    assert res["exists"] is True
    assert len(res["lines"]) == 5
    assert res["lines"] == all_lines[-5:]
    assert res["text"] == "\n".join(all_lines[-5:])
    assert res["size_bytes"] == log_path.stat().st_size
    assert isinstance(res["mtime"], float)
    # Confirm no truncated leading fragment leaked in.
    for line in res["lines"]:
        assert line.startswith("line-")


def test_read_stack_log_tail_guards_bool_and_clamps_bounds(tmp_path: Path) -> None:
    mgr = StackManager(ws_dir=tmp_path / "ws", var_dir=tmp_path / "var", user="r550")
    log_path = mgr.var_dir / "logs" / "stack.log"
    total = MAX_LOG_TAIL_LINES + 50
    all_lines = [f"L{i}" for i in range(total)]
    log_path.write_text("\n".join(all_lines) + "\n", encoding="utf-8")

    # bool True/False must fall back to defaults rather than being treated as int 1/0.
    res_true = mgr.read_stack_log_tail(max_lines=True, max_bytes=True)  # type: ignore[arg-type]
    assert len(res_true["lines"]) == DEFAULT_LOG_TAIL_LINES
    assert res_true["lines"] == all_lines[-DEFAULT_LOG_TAIL_LINES:]

    res_false = mgr.read_stack_log_tail(max_lines=False, max_bytes=False)  # type: ignore[arg-type]
    assert len(res_false["lines"]) == DEFAULT_LOG_TAIL_LINES
    assert res_false["lines"] == all_lines[-DEFAULT_LOG_TAIL_LINES:]

    # Clamp lower and upper bounds to 1..500.
    assert len(mgr.read_stack_log_tail(max_lines=0)["lines"]) == 1
    assert len(mgr.read_stack_log_tail(max_lines=-20)["lines"]) == 1
    assert len(mgr.read_stack_log_tail(max_lines=9999)["lines"]) == 500


# ---------------------------------------------------------------------------
# 2. GET /api/monitor/logs?lines=...
# ---------------------------------------------------------------------------


def test_monitor_logs_endpoint_read_only_schema_and_clamping(tmp_path: Path) -> None:
    client, mgr, bridge = _make_monitor(tmp_path)

    # Missing file returns exists=False cleanly.
    missing = client.get("/api/monitor/logs")
    assert missing.status_code == 200
    assert missing.headers.get("cache-control") == "no-store"
    missing_body = missing.json()
    assert set(missing_body.keys()) >= {"exists", "lines", "text", "size_bytes", "mtime"}
    assert missing_body["exists"] is False

    # Populate > 500 lines and verify clamping across 0, -5, 1, 500, 9999.
    log_path = mgr.var_dir / "logs" / "stack.log"
    all_lines = [f"entry-{i}" for i in range(600)]
    log_path.write_text("\n".join(all_lines) + "\n", encoding="utf-8")

    for req_lines, expected_count in [(0, 1), (-5, 1), (1, 1), (5, 5), (500, 500), (9999, 500)]:
        resp = client.get(f"/api/monitor/logs?lines={req_lines}")
        assert resp.status_code == 200
        body = resp.json()
        assert body["exists"] is True
        assert len(body["lines"]) == expected_count
        assert body["lines"] == all_lines[-expected_count:]
        assert body["text"] == "\n".join(all_lines[-expected_count:])
        assert body["size_bytes"] == log_path.stat().st_size
        assert isinstance(body["mtime"], float)

    # Endpoint must reject mutating HTTP methods.
    for method in ("POST", "PUT", "PATCH", "DELETE"):
        resp = client.request(method, "/api/monitor/logs", json={"lines": 10})
        assert resp.status_code in (404, 405)

    assert bridge.supervisor.events == []


# ---------------------------------------------------------------------------
# 3. WS /ws/monitor: camera allowlist + watch lifecycle + logs stream
# ---------------------------------------------------------------------------


def test_ws_monitor_camera_allowlist_push_and_disconnect_cleanup(tmp_path: Path) -> None:
    assert MONITOR_ALLOWED_IMAGE_TOPICS == frozenset(
        {"/camera/image/compressed", "/hsv/debug/compressed"}
    )
    client, _mgr, bridge = _make_monitor(tmp_path)

    with client.websocket_connect("/ws/monitor") as ws:
        # Unknown topic must be ignored (no register_image_watch, no frame pushed).
        ws.send_json(
            {
                "type": "subscribe",
                "streams": ["camera"],
                "image_topic": "/forbidden/raw_topic",
                "image_fps": 5,
            }
        )
        time.sleep(0.15)
        assert bridge.watch_events == []
        assert bridge.active_watches == {}

        # Allowlisted topic registers watch and pushes frame.
        ws.send_json(
            {
                "type": "subscribe",
                "streams": ["camera"],
                "image_topic": "/camera/image/compressed",
                "image_fps": 5,
            }
        )
        img_msg = None
        for _ in range(10):
            msg = ws.receive_json()
            if msg.get("type") == "image":
                img_msg = msg
                break
        assert img_msg is not None
        assert img_msg["topic"] == "/camera/image/compressed"
        assert img_msg["data_b64"] == "AAAA"
        assert ("register", "/camera/image/compressed") in bridge.watch_events
        assert bridge.active_watches.get("/camera/image/compressed") == 1

        # Switching to the other allowlisted topic unregisters old and registers new.
        ws.send_json(
            {
                "type": "subscribe",
                "streams": ["camera"],
                "image_topic": "/hsv/debug/compressed",
                "image_fps": 5,
            }
        )
        hsv_msg = None
        for _ in range(10):
            msg = ws.receive_json()
            if msg.get("type") == "image" and msg.get("topic") == "/hsv/debug/compressed":
                hsv_msg = msg
                break
        assert hsv_msg is not None
        assert hsv_msg["data_b64"] == "BBBB"
        assert bridge.active_watches.get("/camera/image/compressed") is None
        assert bridge.active_watches.get("/hsv/debug/compressed") == 1

    # On disconnect, watch MUST be unregistered and ControlSupervisor untouched.
    assert bridge.active_watches == {}
    assert ("unregister", "/hsv/debug/compressed") in bridge.watch_events
    assert bridge.supervisor.events == []


def test_ws_monitor_logs_stream_pushes_initial_and_updates(tmp_path: Path) -> None:
    client, mgr, bridge = _make_monitor(tmp_path)
    log_path = mgr.var_dir / "logs" / "stack.log"
    log_path.write_text("boot-line-1\n", encoding="utf-8")

    with client.websocket_connect("/ws/monitor") as ws:
        ws.send_json({"type": "subscribe", "streams": ["logs"], "log_lines": 50})
        first = None
        for _ in range(10):
            msg = ws.receive_json()
            if msg.get("type") == "logs":
                first = msg
                break
        assert first is not None
        assert first["exists"] is True
        assert first["lines"] == ["boot-line-1"]
        assert first["text"] == "boot-line-1"

        # Append to stack.log and verify WS pushes updated payload.
        with log_path.open("a", encoding="utf-8") as fh:
            fh.write("runtime-line-2\n")

        updated = None
        for _ in range(20):
            msg = ws.receive_json()
            if msg.get("type") == "logs" and "runtime-line-2" in msg.get("lines", []):
                updated = msg
                break
        assert updated is not None
        assert updated["lines"] == ["boot-line-1", "runtime-line-2"]
        assert updated["size_bytes"] == log_path.stat().st_size

    assert bridge.supervisor.events == []


# ---------------------------------------------------------------------------
# 4. :9444 route safety invariant
# ---------------------------------------------------------------------------


def test_monitor_app_has_zero_ws_control_and_zero_mutating_routes(tmp_path: Path) -> None:
    client, _mgr, _bridge = _make_monitor(tmp_path)
    for route in client.app.routes:
        path = getattr(route, "path", "")
        assert path != "/ws/control"
        methods = getattr(route, "methods", set()) or set()
        assert not (methods & {"POST", "PUT", "PATCH", "DELETE"}), (
            f"Unexpected mutating route on :9444: {path} {methods}"
        )


# ---------------------------------------------------------------------------
# 5. Responsive UI & wording (styles.css, monitor.html, monitor.js)
# ---------------------------------------------------------------------------


def test_monitor_responsive_css_and_dom_contracts() -> None:
    css = (STATIC_DIR / "styles.css").read_text(encoding="utf-8")
    html = (STATIC_DIR / "monitor.html").read_text(encoding="utf-8")
    js = (STATIC_DIR / "monitor.js").read_text(encoding="utf-8")

    # canvas#mon-map-canvas has width: 100% and aspect-ratio: 16 / 9
    canvas_block = re.search(r"canvas#mon-map-canvas\s*\{([^}]*)\}", css, re.S)
    assert canvas_block is not None, "Missing canvas#mon-map-canvas rule in styles.css"
    assert "width: 100%" in canvas_block.group(1)
    assert "aspect-ratio: 16 / 9" in canvas_block.group(1)

    # .mon-grid uses minmax(min(100%, 300px), 1fr)
    grid_block = re.search(r"\.mon-grid\s*\{([^}]*)\}", css, re.S)
    assert grid_block is not None, "Missing .mon-grid rule in styles.css"
    assert "minmax(min(100%, 300px), 1fr)" in grid_block.group(1)

    # .table-scroll wraps .mon-diag-table
    assert re.search(
        r'<div\s+class="table-scroll"[^>]*>\s*<table\s+class="mon-diag-table"',
        html,
        re.S,
    ) is not None, ".table-scroll must wrap .mon-diag-table in monitor.html"

    # @media (max-width: 600px) exists
    assert "@media (max-width: 600px)" in css

    # Camera preview and log viewer DOM elements exist
    for elem_id in (
        "mon-cam-enable",
        "mon-cam-topic",
        "mon-cam-fps",
        "mon-cam-img",
        "mon-log-autoscroll",
        "mon-log-refresh",
        "mon-log-view",
    ):
        assert f'id="{elem_id}"' in html, f"Missing #{elem_id} in monitor.html"
        assert elem_id in js, f"monitor.js does not wire #{elem_id}"

    # Uses 車載系統 instead of legacy wording (escaped to avoid glossary test self-match).
    legacy_word = "\u5806\u758a"
    assert "車載系統" in html
    assert "車載系統" in js
    assert legacy_word not in html
    assert legacy_word not in js
