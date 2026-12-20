"""Black-box seam tests for Slice B: HTTP/WS default, plain-language UI, and VLM controls."""

from __future__ import annotations

import ast
import importlib.util
import logging
from pathlib import Path
import re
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
        rclpy_mod.init = lambda args=None: None  # type: ignore[attr-defined]
        rclpy_mod.try_shutdown = lambda: None  # type: ignore[attr-defined]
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
        sys.modules["tf2_ros"] = types.ModuleType("tf2_ros")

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

from r550_web import server as web_server  # noqa: E402
from r550_web.auth import ensure_token  # noqa: E402
from r550_web.server import (  # noqa: E402
    DEFAULT_WEB_PORT,
    DEFAULT_WEB_TLS,
    _parse_args,
    create_app,
)
from r550_web.stack_manager import StackManager  # noqa: E402

WEB_PKG_ROOT = Path(__file__).resolve().parents[1]
STATIC_DIR = WEB_PKG_ROOT / "r550_web" / "static"
LAUNCH_FILE = WEB_PKG_ROOT / "launch" / "web.launch.py"


class _FakeSupervisor:
    def snapshot(self) -> dict[str, Any]:
        return {
            "mode": "IDLE",
            "strict_hold": True,
            "action": "stop",
            "vx": 0.0,
            "wz": 0.0,
            "speed": 0.1,
            "turn_radius": 0.5,
            "estop_reason": "",
            "connected": True,
        }

    def disarm_to_idle(self) -> dict[str, Any]:
        return self.snapshot()


class _FakeRosBridge:
    def __init__(self) -> None:
        self.node = types.SimpleNamespace(destroy_node=lambda: None)
        self.supervisor = _FakeSupervisor()

    def start_spinner(self) -> None:
        pass

    def close(self) -> None:
        pass

    def get_status_snapshot(self) -> dict[str, Any]:
        return {
            "safety": {
                "mode": "COMMANDS_DISABLED",
                "commands_enabled": False,
                "estop_latched": False,
                "block_reason": "COMMANDS_DISABLED",
            },
            "mission": {"inner_state": "NONE", "target_laps": 2, "completed_laps": 0},
            "control": self.supervisor.snapshot(),
            "battery": {"voltage": 12.1, "percent": 80.0, "low_alert": False},
            "odom": {"vx": 0.0, "wz": 0.0},
        }

    def get_vlm_history(self) -> tuple[int, list[dict[str, Any]]]:
        return 0, []

    def get_map_raw(self) -> Any:
        return None


class _FakeSchemaRegistry:
    def __init__(self, groups: list[dict[str, Any]] | None = None) -> None:
        self._groups = groups or []

    def enriched_schemas(self, _node: Any) -> list[dict[str, Any]]:
        return list(self._groups)

    def discover(self) -> list[dict[str, Any]]:
        return list(self._groups)

    def apply_group_parameters(
        self, _node: Any, target_node: str, values: dict[str, Any]
    ) -> dict[str, Any]:
        return {"ok": True, "node": target_node, "applied": dict(values)}


# ---------------------------------------------------------------------------
# 1. server.py & web.launch.py: HTTP/WS default, TLS opt-in, /ca.crt, logging
# ---------------------------------------------------------------------------


def test_default_tls_is_false_and_env_or_flag_enables_tls(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """R550_WEB_TLS defaults to false; R550_WEB_TLS=true or --tls enables HTTPS/WSS."""
    monkeypatch.delenv("R550_WEB_TLS", raising=False)
    monkeypatch.delenv("R550_WEB_PORT", raising=False)
    assert DEFAULT_WEB_PORT == 9443
    assert DEFAULT_WEB_TLS is False

    parsed_default, _ = _parse_args([])
    assert parsed_default.port == 9443
    assert parsed_default.tls is False

    parsed_flag, _ = _parse_args(["--tls"])
    assert parsed_flag.tls is True

    for truthy in ("true", "TRUE", "1", "yes", "on"):
        monkeypatch.setenv("R550_WEB_TLS", truthy)
        parsed_env, _ = _parse_args([])
        assert parsed_env.tls is True, f"Expected R550_WEB_TLS={truthy!r} to enable TLS"

    for falsy in ("false", "0", "no", "off", ""):
        monkeypatch.setenv("R550_WEB_TLS", falsy)
        parsed_env, _ = _parse_args([])
        assert parsed_env.tls is False, f"Expected R550_WEB_TLS={falsy!r} to keep TLS off"


def test_web_launch_defaults_tls_false_and_exports_env() -> None:
    """web.launch.py declares tls argument with default_value='false' and maps R550_WEB_TLS."""
    src = LAUNCH_FILE.read_text(encoding="utf-8")
    assert re.search(
        r'DeclareLaunchArgument\(\s*["\']tls["\'][^)]*default_value\s*=\s*["\']false["\']',
        src,
        re.DOTALL,
    ), "web.launch.py must declare launch arg 'tls' with default_value='false'"
    assert re.search(
        r'SetEnvironmentVariable\(\s*["\']R550_WEB_TLS["\']\s*,\s*LaunchConfiguration\(\s*["\']tls["\']\s*\)\s*\)',
        src,
    ), "web.launch.py must export R550_WEB_TLS from LaunchConfiguration('tls')"


def test_create_app_without_cert_manager_serves_health_and_returns_404_for_ca_crt(
    tmp_path: Path,
) -> None:
    """create_app(..., cert_manager=None) starts cleanly and returns 404 on /ca.crt."""
    ws_dir = tmp_path / "ws"
    var_dir = tmp_path / "var"
    ws_dir.mkdir(parents=True, exist_ok=True)
    token = ensure_token(var_dir / "certs")
    stack_mgr = StackManager(ws_dir=ws_dir, var_dir=var_dir, sim_mode=True, user="r550")
    bridge = _FakeRosBridge()
    schema_reg = _FakeSchemaRegistry()

    app = create_app(
        token=token,
        cert_manager=None,
        stack_manager=stack_mgr,
        schema_registry=schema_reg,  # type: ignore[arg-type]
        ros_bridge=bridge,  # type: ignore[arg-type]
    )
    with TestClient(app) as client:
        health = client.get("/api/health")
        assert health.status_code == 200
        assert health.json()["status"] == "ok"

        ca = client.get("/ca.crt")
        assert ca.status_code == 404


def test_main_startup_logs_exact_url_and_token_command_for_http_and_https(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    caplog: pytest.LogCaptureFixture,
) -> None:
    """main() logs http:// (default) or https:// (--tls / R550_WEB_TLS=true) and cat <var_dir>/certs/console_token."""
    ws_dir = tmp_path / "ws"
    var_dir = tmp_path / "var"
    ws_dir.mkdir(parents=True, exist_ok=True)

    captured_configs: list[dict[str, Any]] = []

    class _FakeConfig:
        def __init__(self, app: Any, **kwargs: Any) -> None:
            self.app = app
            self.kwargs = kwargs
            captured_configs.append(kwargs)

    class _FakeServer:
        def __init__(self, config: _FakeConfig) -> None:
            self.config = config
            self.should_exit = False

        async def serve(self) -> None:
            return None

    class _FakeCertManager:
        def __init__(self, certs_dir: Path) -> None:
            self.certs_dir = certs_dir
            self.ca_crt = certs_dir / "ca.crt"
            self.ssl_context = object()

        def start_monitor(self) -> None:
            pass

        def stop_monitor(self) -> None:
            pass

    monkeypatch.setenv("USER", "r550")
    monkeypatch.setattr(web_server.rclpy, "init", lambda args=None: None, raising=False)
    monkeypatch.setattr(web_server.rclpy, "try_shutdown", lambda: None, raising=False)
    monkeypatch.setattr(web_server, "RosBridge", _FakeRosBridge)
    monkeypatch.setattr(web_server, "CertManager", _FakeCertManager)
    monkeypatch.setattr(web_server.uvicorn, "Config", _FakeConfig, raising=False)
    monkeypatch.setattr(web_server.uvicorn, "Server", _FakeServer, raising=False)

    expected_token_cmd = f"cat {var_dir / 'certs'}/console_token"

    # 1) Default HTTP/WS
    monkeypatch.delenv("R550_WEB_TLS", raising=False)
    captured_configs.clear()
    with caplog.at_level(logging.INFO, logger=web_server.__name__):
        caplog.clear()
        rc = web_server.main(
            [
                "--host",
                "127.0.0.1",
                "--port",
                "9443",
                "--monitor-port",
                "9444",
                "--var-dir",
                str(var_dir),
                "--ws-dir",
                str(ws_dir),
            ]
        )
    assert rc == 0
    http_logs = "\n".join(r.getMessage() for r in caplog.records)
    assert "http://127.0.0.1:9443" in http_logs
    assert "https://127.0.0.1:9443" not in http_logs
    assert expected_token_cmd in http_logs
    assert "ssl_context_factory" not in captured_configs[0]

    # 2) Opt-in HTTPS/WSS via --tls
    captured_configs.clear()
    with caplog.at_level(logging.INFO, logger=web_server.__name__):
        caplog.clear()
        rc = web_server.main(
            [
                "--host",
                "127.0.0.1",
                "--port",
                "9443",
                "--monitor-port",
                "9444",
                "--tls",
                "--var-dir",
                str(var_dir),
                "--ws-dir",
                str(ws_dir),
            ]
        )
    assert rc == 0
    https_logs = "\n".join(r.getMessage() for r in caplog.records)
    assert "https://127.0.0.1:9443" in https_logs
    assert expected_token_cmd in https_logs
    assert "ssl_context_factory" in captured_configs[0]

    # 3) Opt-in HTTPS/WSS via R550_WEB_TLS=true
    monkeypatch.setenv("R550_WEB_TLS", "true")
    captured_configs.clear()
    with caplog.at_level(logging.INFO, logger=web_server.__name__):
        caplog.clear()
        rc = web_server.main(
            [
                "--host",
                "127.0.0.1",
                "--port",
                "9443",
                "--monitor-port",
                "9444",
                "--var-dir",
                str(var_dir),
                "--ws-dir",
                str(ws_dir),
            ]
        )
    assert rc == 0
    env_logs = "\n".join(r.getMessage() for r in caplog.records)
    assert "https://127.0.0.1:9443" in env_logs
    assert expected_token_cmd in env_logs
    assert "ssl_context_factory" in captured_configs[0]


# ---------------------------------------------------------------------------
# 2. Plain-language UI labels & CA certificate link gating
# ---------------------------------------------------------------------------


def test_plain_language_ui_labels_and_old_jargon_removed() -> None:
    """Tabs, buttons, headings, and chips use plain-language labels; old jargon is gone."""
    index_html = (STATIC_DIR / "index.html").read_text(encoding="utf-8")
    app_js = (STATIC_DIR / "app.js").read_text(encoding="utf-8")
    teleop_js = (STATIC_DIR / "teleop.js").read_text(encoding="utf-8")
    mission_js = (STATIC_DIR / "mission.js").read_text(encoding="utf-8")
    vlm_js = (STATIC_DIR / "vlm.js").read_text(encoding="utf-8")

    # Tabs in index.html
    for tab_label in ("手動遙控", "自動跑圈", "參數設定", "AI 畫面辨識"):
        assert tab_label in index_html, f"Missing tab label {tab_label!r} in index.html"

    # Chip in index.html and updated in app.js
    assert 'id="chip-stack"' in index_html
    assert "車載系統" in index_html
    assert "車載系統" in app_js

    # Mission plain-language start button
    assert "開始自動跑圈" in mission_js

    # Teleop stack lifecycle & preflight plain-language labels
    for label in ("啟動車載系統", "關閉車載系統", "車載系統啟停 &amp; 硬體檢查"):
        assert label in teleop_js, f"Missing plain-language label {label!r} in teleop.js"

    # Old jargon must be absent across console UI files
    combined = "\n".join((index_html, app_js, teleop_js, mission_js, vlm_js))
    for old_jargon in ("Arm & Run 武裝啟動", "Arm &amp; Run 武裝啟動", "啟動 ROS 堆疊", "關閉全部節點"):
        assert old_jargon not in combined, f"Old jargon {old_jargon!r} still present in UI"


def test_ca_cert_download_gated_behind_https_protocol() -> None:
    """'下載 CA 憑證' link is rendered only when window.location.protocol === 'https:'."""
    teleop_js = (STATIC_DIR / "teleop.js").read_text(encoding="utf-8")
    assert "下載 CA 憑證" in teleop_js
    assert re.search(
        r'window\.location\.protocol\s*===\s*["\']https:["\']\s*\?[^:]*下載 CA 憑證',
        teleop_js,
        re.DOTALL,
    ), "CA cert download link must be conditionally gated on window.location.protocol === 'https:'"


# ---------------------------------------------------------------------------
# 3. VLM controls inside VLM tab with zero duplication in Settings tab
# ---------------------------------------------------------------------------


def test_vlm_tab_owns_schema_controls_and_settings_tab_skips_vlm() -> None:
    """vlm.js renders /r550_vlm schema controls, toggle, unload, and delegates Apply/Save/Reset via schema_form.js; settings.js skips /r550_vlm."""
    vlm_js = (STATIC_DIR / "vlm.js").read_text(encoding="utf-8")
    settings_js = (STATIC_DIR / "settings.js").read_text(encoding="utf-8")
    schema_form_js = (STATIC_DIR / "schema_form.js").read_text(encoding="utf-8")

    # vlm.js fetches schema and selects /r550_vlm group
    assert '"/api/settings/schema"' in vlm_js
    assert '"/r550_vlm"' in vlm_js

    # Immediate toggle button (啟用辨識 / 暫停辨識) and unload button (卸載模型)
    assert 'id="vlm-toggle-paused"' in vlm_js
    assert "啟用辨識" in vlm_js
    assert "暫停辨識" in vlm_js
    assert 'id="vlm-unload"' in vlm_js
    assert "卸載模型" in vlm_js

    # Both vlm.js and settings.js share bindSchemaActions from schema_form.js
    for name, src in (("vlm.js", vlm_js), ("settings.js", settings_js)):
        assert re.search(
            r'import\s*\{[^}]*\bbindSchemaActions\b[^}]*\}\s*from\s*["\']\./schema_form\.js["\']',
            src,
        ), f"{name} must import bindSchemaActions from ./schema_form.js"
        assert "bindSchemaActions(" in src, f"{name} must call bindSchemaActions"

    # Apply / Save / Reset actions rendered in vlm.js and wired to declarative endpoints in schema_form.js
    for action_attr, endpoint in (
        ('data-act="apply"', '"/api/settings/apply"'),
        ('data-act="save"', '"/api/settings/save"'),
        ('data-act="reset"', '"/api/settings/reset"'),
    ):
        assert action_attr in vlm_js, f"Missing {action_attr} in vlm.js"
        assert action_attr in schema_form_js, f"Missing {action_attr} handler in schema_form.js"
        assert endpoint in schema_form_js, f"Missing {endpoint} call in schema_form.js"

    # VLM tab must NOT use the old duplicate endpoint
    assert "/api/vlm/params" not in vlm_js

    # settings.js must skip /r550_vlm so there is no duplicate form
    assert re.search(
        r'if\s*\(\s*group\.node\s*===\s*["\']/r550_vlm["\']\s*\)\s*continue\s*;',
        settings_js,
    ), "settings.js must skip /r550_vlm group to avoid duplicate controls"


def test_slice_b_zero_cross_package_imports_and_banned_libs() -> None:
    """No cross-package internal imports or banned libraries (cv_bridge, gradio) in r550_web."""
    forbidden = {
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
                    assert alias.name.split(".")[0] not in forbidden, f"{alias.name} in {py_file}"
            elif isinstance(node, ast.ImportFrom) and node.module:
                assert node.module.split(".")[0] not in forbidden, f"{node.module} in {py_file}"
