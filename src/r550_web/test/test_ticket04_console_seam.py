"""Black-box seam tests for Ticket 04: :9443 Control Console simplification, motor toggle, and arm guard."""

from __future__ import annotations

import ast
import importlib
import importlib.util
from pathlib import Path
import re
import subprocess
import sys
import types
from typing import Any

from fastapi.testclient import TestClient
import pytest


def _install_host_stubs_if_needed() -> None:
    """Provide minimal stubs for POSIX/ROS2 modules when running host-side on Windows without ROS."""
    if importlib.util.find_spec("pwd") is None and "pwd" not in sys.modules:
        pwd_mod = types.ModuleType("pwd")
        pwd_mod.getpwuid = lambda _uid: types.SimpleNamespace(pw_name="r550")  # type: ignore[attr-defined]
        sys.modules["pwd"] = pwd_mod

    if importlib.util.find_spec("rclpy") is None and "rclpy" not in sys.modules:
        rclpy_mod = types.ModuleType("rclpy")
        rclpy_exec_mod = types.ModuleType("rclpy.executors")
        rclpy_exec_mod.SingleThreadedExecutor = object  # type: ignore[attr-defined]
        rclpy_node_mod = types.ModuleType("rclpy.node")
        rclpy_node_mod.Node = object  # type: ignore[attr-defined]
        rclpy_qos_mod = types.ModuleType("rclpy.qos")
        for attr in ("DurabilityPolicy", "HistoryPolicy", "QoSProfile", "ReliabilityPolicy"):
            setattr(rclpy_qos_mod, attr, object)
        sys.modules["rclpy"] = rclpy_mod
        sys.modules["rclpy.executors"] = rclpy_exec_mod
        sys.modules["rclpy.node"] = rclpy_node_mod
        sys.modules["rclpy.qos"] = rclpy_qos_mod

    if importlib.util.find_spec("r550_msgs") is None and "r550_msgs" not in sys.modules:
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

    if importlib.util.find_spec("std_srvs") is None and "std_srvs" not in sys.modules:
        std_srvs = types.ModuleType("std_srvs")
        std_srvs_srv = types.ModuleType("std_srvs.srv")

        class _Trigger:
            class Request:
                pass

        std_srvs_srv.Trigger = _Trigger  # type: ignore[attr-defined]
        sys.modules["std_srvs"] = std_srvs
        sys.modules["std_srvs.srv"] = std_srvs_srv

    for pkg_name, cls_names in (
        ("geometry_msgs", ("PoseStamped", "Twist")),
        ("nav_msgs", ("OccupancyGrid", "Odometry", "Path")),
        ("sensor_msgs", ("BatteryState", "CompressedImage", "LaserScan")),
    ):
        if importlib.util.find_spec(pkg_name) is None and pkg_name not in sys.modules:
            pkg = types.ModuleType(pkg_name)
            msg_sub = types.ModuleType(f"{pkg_name}.msg")
            for cls_name in cls_names:
                setattr(msg_sub, cls_name, object)
            sys.modules[pkg_name] = pkg
            sys.modules[f"{pkg_name}.msg"] = msg_sub

    if importlib.util.find_spec("tf2_ros") is None and "tf2_ros" not in sys.modules:
        sys.modules["tf2_ros"] = types.ModuleType("tf2_ros")

    if importlib.util.find_spec("ament_index_python") is None and "ament_index_python" not in sys.modules:
        ament_mod = types.ModuleType("ament_index_python")
        ament_pkgs = types.ModuleType("ament_index_python.packages")
        ament_pkgs.get_package_share_directory = lambda _pkg: ""  # type: ignore[attr-defined]
        ament_res = types.ModuleType("ament_index_python.resources")
        ament_res.get_resource = lambda _rtype, _pkg: ("", "")  # type: ignore[attr-defined]
        ament_res.get_resources = lambda _rtype: {}  # type: ignore[attr-defined]
        sys.modules["ament_index_python"] = ament_mod
        sys.modules["ament_index_python.packages"] = ament_pkgs
        sys.modules["ament_index_python.resources"] = ament_res

    if importlib.util.find_spec("rcl_interfaces") is None and "rcl_interfaces" not in sys.modules:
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

    if importlib.util.find_spec("uvicorn") is None and "uvicorn" not in sys.modules:
        sys.modules["uvicorn"] = types.ModuleType("uvicorn")


_install_host_stubs_if_needed()

from r550_web.auth import ensure_token  # noqa: E402
from r550_web.certs import CertManager  # noqa: E402
from r550_web.server import create_app  # noqa: E402
from r550_web.stack_manager import (  # noqa: E402
    WEB_DEFAULT_ENABLE_COMMANDS,
    StackManager,
)


WEB_PKG_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = WEB_PKG_ROOT.parents[1]
STATIC_DIR = WEB_PKG_ROOT / "r550_web" / "static"


# ---------------------------------------------------------------------------
# Fake collaborators for FastAPI TestClient black-box seam
# ---------------------------------------------------------------------------


class _FakeSupervisor:
    def __init__(self) -> None:
        self.mode = "IDLE"
        self.strict_hold = True
        self.arm_calls: list[bool] = []
        self.disarm_calls = 0

    def snapshot(self) -> dict[str, Any]:
        return {
            "mode": self.mode,
            "strict_hold": self.strict_hold,
            "action": "stop",
            "vx": 0.0,
            "wz": 0.0,
            "speed": 0.1,
            "turn_radius": 0.5,
            "estop_reason": "",
            "connected": True,
        }

    def arm_autonomous(self, _now: float, *, strict_hold: bool = False) -> tuple[bool, str]:
        self.arm_calls.append(strict_hold)
        self.mode = "AUTONOMOUS"
        self.strict_hold = strict_hold
        return True, "armed"

    def disarm_to_idle(self) -> dict[str, Any]:
        self.disarm_calls += 1
        self.mode = "IDLE"
        return self.snapshot()

    def reset_estop(self) -> dict[str, Any]:
        self.mode = "IDLE"
        return self.snapshot()


class _FakeRosBridge:
    def __init__(self, *, commands_enabled: bool = False) -> None:
        self.node = object()
        self.supervisor = _FakeSupervisor()
        self.commands_enabled = commands_enabled
        self.include_safety_snapshot = True
        self.service_calls: list[tuple[str, Any]] = []
        self.published_controls: list[dict[str, Any]] = []

    def get_status_snapshot(self) -> dict[str, Any]:
        safety = (
            {
                "mode": "IDLE" if self.commands_enabled else "COMMANDS_DISABLED",
                "commands_enabled": self.commands_enabled,
                "estop_latched": False,
                "block_reason": "IDLE_DISARMED" if self.commands_enabled else "COMMANDS_DISABLED",
            }
            if self.include_safety_snapshot
            else {}
        )
        return {
            "safety": safety,
            "mission": {"inner_state": "NONE", "target_laps": 2, "completed_laps": 0},
            "control": self.supervisor.snapshot(),
            "battery": {"voltage": 12.2, "percent": 85.0, "low_alert": False},
            "odom": {"vx": 0.0, "wz": 0.0},
        }

    def _publish_control(self, decision: dict[str, Any], force_zero: bool = False) -> None:
        self.published_controls.append({"decision": decision, "force_zero": force_zero})

    async def call_service(
        self, _srv_type: Any, srv_name: str, req: Any, timeout_sec: float = 1.0
    ) -> Any:
        self.service_calls.append((srv_name, req))
        return types.SimpleNamespace(success=True, message=f"{srv_name}:ok")

    def trigger_estop(self, reason: str) -> dict[str, Any]:
        return {"mode": "ESTOP", "estop_reason": reason}

    def get_vlm_history(self) -> tuple[int, list[dict[str, Any]]]:
        return 0, []

    def get_map_raw(self) -> Any:
        return None


class _FakeSchemaRegistry:
    def __init__(self, *, raise_on_apply: bool = False) -> None:
        self.raise_on_apply = raise_on_apply
        self.applied: list[tuple[str, dict[str, Any]]] = []

    def enriched_schemas(self, _node: Any) -> list[dict[str, Any]]:
        return []

    def discover(self) -> list[dict[str, Any]]:
        return []

    def apply_group_parameters(
        self, _node: Any, target_node: str, values: dict[str, Any]
    ) -> dict[str, Any]:
        if self.raise_on_apply:
            raise RuntimeError("node offline")
        self.applied.append((target_node, dict(values)))
        return {"ok": True, "node": target_node, "applied": dict(values)}


def _make_client(
    tmp_path: Path,
    *,
    commands_enabled: bool = False,
    raise_on_apply: bool = False,
) -> tuple[TestClient, str, _FakeRosBridge, _FakeSchemaRegistry, StackManager]:
    ws_dir = tmp_path / "ws"
    var_dir = tmp_path / "var"
    ws_dir.mkdir(parents=True, exist_ok=True)
    certs_dir = var_dir / "certs"
    token = ensure_token(certs_dir)
    cert_mgr = CertManager(
        certs_dir,
        dns_names=("localhost",),
        address_provider=lambda: ["127.0.0.1"],
    )
    stack_mgr = StackManager(
        ws_dir=ws_dir,
        var_dir=var_dir,
        launch_cmd=["ros2", "launch", "r550_bringup", "real_stack.launch.py"],
        sim_mode=True,
        user="r550",
    )
    bridge = _FakeRosBridge(commands_enabled=commands_enabled)
    schema_reg = _FakeSchemaRegistry(raise_on_apply=raise_on_apply)
    app = create_app(
        token=token,
        cert_manager=cert_mgr,
        stack_manager=stack_mgr,
        schema_registry=schema_reg,  # type: ignore[arg-type]
        ros_bridge=bridge,  # type: ignore[arg-type]
    )
    return TestClient(app), token, bridge, schema_reg, stack_mgr


# ---------------------------------------------------------------------------
# 1. Frontend HTML / JS / CSS structure & Glossary compliance
# ---------------------------------------------------------------------------


def test_frontend_single_8way_dpad_and_keyboard_bindings() -> None:
    """Teleop tab retains only the 3x3 8-way D-pad + keyboard bindings; joystick & tilt are gone."""
    teleop_js = (STATIC_DIR / "teleop.js").read_text(encoding="utf-8")
    all_static = "\n".join(p.read_text(encoding="utf-8") for p in STATIC_DIR.iterdir() if p.is_file())

    # All 8 directional drive buttons + center state cell must exist
    expected_actions = {
        "full_left",
        "straight",
        "full_right",
        "left",
        "back",
        "right",
        "back_left",
        "back_right",
    }
    found_actions = set(re.findall(r'data-a="([a-z_]+)"', teleop_js))
    assert found_actions == expected_actions
    assert 'id="teleop-state"' in teleop_js

    # Keyboard bindings: Q/W/E/A/S/D/Z/C, arrows, Space/X
    for key_token in (
        "q:",
        "w:",
        "e:",
        "a:",
        "s:",
        "d:",
        "z:",
        "c:",
        "x:",
        "arrowup:",
        "arrowleft:",
        "arrowdown:",
        "arrowright:",
        '" ":',
    ):
        assert key_token in teleop_js, f"Missing keyboard binding {key_token} in teleop.js"

    # Redundant joystick and tilt controls must be completely removed
    for removed_id in ("joy-pad", "joy-knob", "tilt-dial", "tilt-btn", "onDeviceOrientation"):
        assert removed_id not in all_static, f"Redundant teleop control {removed_id} still present"


def test_frontend_vlm_duplicate_form_removed() -> None:
    """VLM tab keeps only #vlm-unload and #vlm-list; duplicate param form is removed."""
    vlm_js = (STATIC_DIR / "vlm.js").read_text(encoding="utf-8")

    assert 'id="vlm-unload"' in vlm_js
    assert 'id="vlm-list"' in vlm_js
    assert "/api/vlm/unload" in vlm_js
    assert "/api/vlm/history" in vlm_js

    for removed in (
        "vlm-apply",
        "VLM_LANGUAGES",
        "vlm-paused",
        "vlm-interval",
        "vlm-language",
        "vlm-prompt",
        "/api/vlm/params",
    ):
        assert removed not in vlm_js, f"Duplicate VLM form artifact {removed} still in vlm.js"


def test_frontend_motor_toggle_and_distinct_status_banners() -> None:
    """Top bar has #motor-toggle-btn and distinct banner styling for COMMANDS_DISABLED vs IDLE_DISARMED."""
    index_html = (STATIC_DIR / "index.html").read_text(encoding="utf-8")
    app_js = (STATIC_DIR / "app.js").read_text(encoding="utf-8")
    styles_css = (STATIC_DIR / "styles.css").read_text(encoding="utf-8")

    assert 'id="motor-toggle-btn"' in index_html
    assert 'id="mode-banner"' in index_html

    assert "/api/safety/commands" in app_js
    assert "COMMANDS_DISABLED" in app_js
    assert "IDLE_DISARMED" in app_js
    assert "mode-commands-disabled" in app_js
    assert "mode-idle-disarmed" in app_js

    assert ".mode-commands-disabled" in styles_css
    assert ".mode-idle-disarmed" in styles_css
    assert ".motor-toggle.motor-locked" in styles_css
    assert ".motor-toggle.motor-enabled" in styles_css


def test_no_avoid_glossary_terms_in_r550_web() -> None:
    """Zero _Avoid_ terms from GLOSSARY.md appear anywhere in src/r550_web."""
    avoid_terms = (
        "統一控制台",
        "多席位搶佔式遙控頁",
        "獨立重複訂閱之第二橋接程序",
        "具控車權限之監控頁",
        "視覺語言規劃器",
        "緊急煞車腳本",
        "執行目錄",
        "開發工作區",
        "運動控制器",
        "AI 駕駛",
        "定點巡航",
        "離線預先建圖",
        "視覺直接控車",
        "原地旋轉脫困",
        "盲目開環倒車",
    )
    for path in WEB_PKG_ROOT.rglob("*"):
        if not path.is_file() or "__pycache__" in path.parts or path.suffix == ".pyc":
            continue
        if path.resolve() == Path(__file__).resolve():
            continue
        text = path.read_text(encoding="utf-8", errors="replace")
        for term in avoid_terms:
            assert term not in text, f"Forbidden _Avoid_ glossary term {term!r} found in {path}"


# ---------------------------------------------------------------------------
# 2. StackManager.start_stack() & CLI launch default
# ---------------------------------------------------------------------------


def test_stack_manager_web_default_and_explicit_enable_commands(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Web-launched `ros2 launch` defaults to enable_commands:=true and honors explicit false."""
    assert WEB_DEFAULT_ENABLE_COMMANDS is True

    captured_cmds: list[list[str]] = []

    class _FakeProc:
        def __init__(self, pid: int = 4242) -> None:
            self.pid = pid
            self.returncode: int | None = None

        def poll(self) -> int | None:
            return None

    def _fake_popen(cmd: list[str], **_kwargs: Any) -> _FakeProc:
        captured_cmds.append(list(cmd))
        return _FakeProc()

    monkeypatch.setattr(subprocess, "Popen", _fake_popen)

    mgr = StackManager(
        ws_dir=tmp_path / "ws",
        var_dir=tmp_path / "var",
        launch_cmd=["ros2", "launch", "r550_bringup", "real_stack.launch.py"],
        sim_mode=True,
        user="r550",
    )

    # Default web start -> enable_commands:=true
    res_default = mgr.start_stack()
    assert res_default["ok"] is True
    assert "enable_commands:=true" in captured_cmds[-1]
    assert "enable_commands:=false" not in captured_cmds[-1]

    # Reset internal handle to start again with explicit False
    mgr._stack_proc = None
    res_false = mgr.start_stack(enable_commands=False)
    assert res_false["ok"] is True
    assert "enable_commands:=false" in captured_cmds[-1]
    assert "enable_commands:=true" not in captured_cmds[-1]

    # Non-ros2-launch commands are not mutated
    mgr._stack_proc = None
    res_custom = mgr.start_stack(launch_cmd=[sys.executable, "-c", "pass"])
    assert res_custom["ok"] is True
    assert not any(arg.startswith("enable_commands:=") for arg in captured_cmds[-1])

    # Non-bool enable_commands rejected
    mgr._stack_proc = None
    res_bad = mgr.start_stack(enable_commands="true")  # type: ignore[arg-type]
    assert res_bad["ok"] is False
    assert res_bad["error"] == "invalid_payload"


def test_cli_launch_files_keep_enable_commands_false_default() -> None:
    """CLI bringup launch files keep enable_commands default_value='false'."""
    real_launch = REPO_ROOT / "src" / "r550_bringup" / "launch" / "real_stack.launch.py"
    text = real_launch.read_text(encoding="utf-8")
    assert re.search(
        r"DeclareLaunchArgument\(\s*['\"]enable_commands['\"].*?default_value\s*=\s*['\"]false['\"]",
        text,
        re.DOTALL,
    )


# ---------------------------------------------------------------------------
# 3. FastAPI :9443 endpoints: /api/safety/commands, /api/mission/arm, /api/stack/start
# ---------------------------------------------------------------------------


def test_safety_commands_endpoint_auth_validation_and_forwarding(tmp_path: Path) -> None:
    """POST /api/safety/commands enforces auth, strict bool validation, and forwards to /r550_base."""
    client, token, _bridge, schema_reg, _mgr = _make_client(tmp_path)

    # Unauthenticated -> 403
    unauth = client.post("/api/safety/commands", json={"enabled": True})
    assert unauth.status_code == 403

    # Strict bool validation rejects int/str/None/missing
    for bad_payload in ({"enabled": 1}, {"enabled": 0}, {"enabled": "true"}, {"enabled": None}, {}):
        resp = client.post(
            "/api/safety/commands",
            headers={"X-Console-Token": token},
            json=bad_payload,
        )
        assert resp.status_code == 400
        assert resp.json()["error"] == "invalid_payload"

    # Valid true via X-Console-Token
    ok_true = client.post(
        "/api/safety/commands",
        headers={"X-Console-Token": token},
        json={"enabled": True},
    )
    assert ok_true.status_code == 200
    assert ok_true.json()["commands_enabled"] is True
    assert schema_reg.applied[-1] == ("/r550_base", {"enable_commands": True})

    # Valid false via ?k=
    ok_false = client.post(
        f"/api/safety/commands?k={token}",
        json={"enabled": False},
    )
    assert ok_false.status_code == 200
    assert ok_false.json()["commands_enabled"] is False
    assert schema_reg.applied[-1] == ("/r550_base", {"enable_commands": False})


def test_safety_commands_returns_503_when_base_node_unavailable(tmp_path: Path) -> None:
    """POST /api/safety/commands returns 503 if /r550_base parameter service fails."""
    client, token, _bridge, _schema_reg, _mgr = _make_client(tmp_path, raise_on_apply=True)
    resp = client.post(
        "/api/safety/commands",
        headers={"X-Console-Token": token},
        json={"enabled": True},
    )
    assert resp.status_code == 503
    assert resp.json()["error"] == "node_unavailable"


def test_mission_arm_returns_409_when_commands_disabled_and_succeeds_when_enabled(
    tmp_path: Path,
) -> None:
    """POST /api/mission/arm returns 409 Conflict when commands_enabled==False, 200 when True."""
    client, token, bridge, _schema_reg, _mgr = _make_client(tmp_path, commands_enabled=False)

    blocked = client.post(
        "/api/mission/arm",
        headers={"X-Console-Token": token},
        json={"target_laps": 2, "direction": "auto"},
    )
    assert blocked.status_code == 409
    assert blocked.json()["error"] == "commands_disabled"
    assert bridge.service_calls == []
    assert bridge.supervisor.arm_calls == []

    # Flip commands_enabled -> True
    bridge.commands_enabled = True
    allowed = client.post(
        f"/api/mission/arm?k={token}",
        json={"target_laps": 3, "direction": "cw", "visual_events_enabled": True},
    )
    assert allowed.status_code == 200
    assert allowed.json()["ok"] is True
    assert len(bridge.service_calls) == 1
    srv_name, req = bridge.service_calls[0]
    assert srv_name == "/mission/set_mode"
    assert req.mode == "AUTONOMOUS"
    assert req.target_laps == 3
    assert req.direction == "cw"
    assert req.visual_events_enabled is True


def test_stack_start_endpoint_passes_enable_commands_default_and_override(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """POST /api/stack/start defaults enable_commands=True and validates explicit boolean overrides."""
    client, token, _bridge, _schema_reg, stack_mgr = _make_client(tmp_path)

    captured_cmds: list[list[str]] = []

    class _FakeProc:
        pid = 9999

        def poll(self) -> int | None:
            return None

    def _fake_popen(cmd: list[str], **_kwargs: Any) -> _FakeProc:
        captured_cmds.append(list(cmd))
        return _FakeProc()

    monkeypatch.setattr(subprocess, "Popen", _fake_popen)

    # Non-bool enable_commands rejected with 400
    bad = client.post(
        "/api/stack/start",
        headers={"X-Console-Token": token},
        json={"enable_commands": "false"},
    )
    assert bad.status_code == 400
    assert bad.json()["error"] == "invalid_payload"

    # Empty body -> defaults to enable_commands:=true
    ok_default = client.post(
        "/api/stack/start",
        headers={"X-Console-Token": token},
        json={},
    )
    assert ok_default.status_code == 200
    assert "enable_commands:=true" in captured_cmds[-1]

    # Explicit false -> enable_commands:=false
    stack_mgr._stack_proc = None
    ok_false = client.post(
        f"/api/stack/start?k={token}",
        json={"enable_commands": False},
    )
    assert ok_false.status_code == 200
    assert "enable_commands:=false" in captured_cmds[-1]


# ---------------------------------------------------------------------------
# 4. # Ref: traceability & zero cross-package internal imports
# ---------------------------------------------------------------------------


def test_ref_annotations_and_zero_cross_package_internal_imports() -> None:
    """New constant has # Ref: annotation; r550_web has zero cross-package internal imports or banned libs."""
    stack_mgr_src = (WEB_PKG_ROOT / "r550_web" / "stack_manager.py").read_text(encoding="utf-8")
    assert re.search(
        r"#\s*Ref:\s*docs/REFERENCE\.md#HW-STEER.*\nWEB_DEFAULT_ENABLE_COMMANDS\s*=\s*True",
        stack_mgr_src,
    )

    forbidden_pkgs = {
        "r550_base",
        "r550_lidar",
        "r550_sim",
        "r550_navigation",
        "r550_mission",
        "r550_vlm",
        "r550_hsv",
        "r550_fusion",
        "r550_bringup",
        "cv_bridge",
        "gradio",
    }
    for py_file in (WEB_PKG_ROOT / "r550_web").rglob("*.py"):
        tree = ast.parse(py_file.read_text(encoding="utf-8"), filename=str(py_file))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    top = alias.name.split(".")[0]
                    assert top not in forbidden_pkgs, f"Forbidden import {alias.name} in {py_file}"
            elif isinstance(node, ast.ImportFrom) and node.module:
                top = node.module.split(".")[0]
                assert top not in forbidden_pkgs, f"Forbidden import {node.module} in {py_file}"
