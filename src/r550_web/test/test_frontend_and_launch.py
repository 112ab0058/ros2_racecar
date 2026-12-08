"""Tests for native ES Modules static frontend serving, HTTPS REST endpoints, and web.launch.py."""

from __future__ import annotations

import importlib.util
from pathlib import Path
import re
import ssl
import subprocess
import sys
import threading
import time

import httpx
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
import uvicorn

from r550_web.auth import ensure_token
from r550_web.certs import CertManager
from r550_web.ros_bridge import RosBridge
from r550_web.schema_registry import SchemaRegistry
from r550_web.server import create_app
from r550_web.stack_manager import StackManager


def _free_port() -> int:
    import socket

    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def test_frontend_static_assets_and_rest_lifecycle(tmp_path: Path) -> None:
    ws_dir = tmp_path / "ws"
    var_dir = tmp_path / "var"
    ws_dir.mkdir(parents=True)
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
        launch_cmd=[sys.executable, "-c", "import time; time.sleep(10)"],
        sim_mode=True,
    )
    schema_reg = SchemaRegistry(var_dir=var_dir, use_ament_index=False)

    rclpy.init()
    bridge = RosBridge()
    executor = SingleThreadedExecutor()
    executor.add_node(bridge.node)
    spin_stop = threading.Event()
    spin_thread = threading.Thread(
        target=lambda: _spin_until(executor, spin_stop),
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
        ssl_context_factory=lambda _c, _d: cert_mgr.ssl_context,
    )
    server = uvicorn.Server(config)
    srv_thread = threading.Thread(target=server.run, daemon=True)
    srv_thread.start()

    ca_ctx = ssl.create_default_context(cafile=str(cert_mgr.ca_crt))
    base = f"https://127.0.0.1:{port}"
    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        try:
            if httpx.get(f"{base}/api/health", verify=ca_ctx, timeout=0.5).status_code == 200:
                break
        except Exception:
            time.sleep(0.05)

    try:
        idx = httpx.get(f"{base}/?k={token}", verify=ca_ctx, timeout=2.0)
        assert idx.status_code == 200
        assert "/static/app.js" in idx.text
        assert "E-STOP" in idx.text

        # Static assets load WITHOUT ?k={token} or auth headers (browser ES modules / CSS)
        for asset in (
            "/static/styles.css",
            "/static/app.js",
            "/static/audio.js",
            "/static/teleop.js",
            "/static/mission.js",
            "/static/settings.js",
            "/static/vlm.js",
        ):
            r = httpx.get(f"{base}{asset}", verify=ca_ctx, timeout=2.0)
            assert r.status_code == 200, f"Missing unauthenticated asset {asset}"
            assert token not in r.text
            if asset == "/static/app.js":
                assert "localStorage" not in r.text

        # Protected API still rejects unauthenticated requests
        unauth_status = httpx.get(f"{base}/api/status", verify=ca_ctx, timeout=2.0)
        assert unauth_status.status_code == 403

        teleop_js = httpx.get(f"{base}/static/teleop.js", verify=ca_ctx, timeout=2.0).text
        for ev in (
            "pointerup",
            "pointercancel",
            "lostpointercapture",
            "visibilitychange",
            "blur",
            "pagehide",
        ):
            assert ev in teleop_js, f"Missing safety release handler {ev} in teleop.js"

        audio_js = httpx.get(f"{base}/static/audio.js", verify=ca_ctx, timeout=2.0).text
        assert "audioSession" in audio_js
        assert "playback" in audio_js
        assert "COMPLETED" in audio_js

        vlm_js = httpx.get(f"{base}/static/vlm.js", verify=ca_ctx, timeout=2.0).text
        vlm_block = vlm_js.split("export const VLM_LANGUAGES = [", 1)[1].split("];", 1)[0]
        assert "Chinese - Traditional Chinese" in vlm_block
        assert "Swahili" in vlm_block

        lang_entries = re.findall(r'\["[^"]+",\s*"[^"]+"\]', vlm_block)
        assert len(lang_entries) == 119

        # REST preflight + stack start/stop lifecycle
        pre = httpx.get(f"{base}/api/preflight?k={token}", verify=ca_ctx, timeout=2.0)
        assert pre.status_code == 200
        st_start = httpx.post(f"{base}/api/stack/start?k={token}", verify=ca_ctx, timeout=2.0)
        assert st_start.status_code == 200
        assert st_start.json()["ok"] is True
        st_stop = httpx.post(f"{base}/api/stack/stop?k={token}", verify=ca_ctx, timeout=2.0)
        assert st_stop.status_code == 200
        assert st_stop.json()["ok"] is True
    finally:
        server.should_exit = True
        srv_thread.join(timeout=3.0)
        bridge.close()
        spin_stop.set()
        spin_thread.join(timeout=2.0)
        executor.shutdown()
        bridge.node.destroy_node()
        rclpy.try_shutdown()
        stack_mgr.close()


def _spin_until(executor: SingleThreadedExecutor, stop_event: threading.Event) -> None:
    while not stop_event.is_set():
        executor.spin_once(timeout_sec=0.02)


def test_web_launch_file_generates_description() -> None:
    launch_file = Path(__file__).resolve().parent.parent / "launch" / "web.launch.py"
    assert launch_file.is_file()
    spec = importlib.util.spec_from_file_location("r550_web_launch", launch_file)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    ld = mod.generate_launch_description()
    assert ld is not None
    assert len(ld.entities) >= 1


def test_web_console_cli_help() -> None:
    res = subprocess.run(
        [sys.executable, "-m", "r550_web.server", "--help"],
        capture_output=True,
        text=True,
        timeout=5.0,
    )
    assert res.returncode == 0
    assert "R550 Unified Web Console" in res.stdout
