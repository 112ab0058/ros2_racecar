"""FastAPI + Uvicorn server for R550 Control Console (:9443) and Telemetry Monitor (:9444)."""

from __future__ import annotations

import argparse
import asyncio
from contextlib import asynccontextmanager
import itertools
import json
import logging
import math
import os
from pathlib import Path
import time
from typing import Any

from fastapi import FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, HTMLResponse, JSONResponse, Response
from r550_msgs.srv import ResetEstop, SetMissionMode
import rclpy
from std_srvs.srv import Trigger
import uvicorn

from .auth import (
    TokenRedactFilter,
    ensure_token,
    extract_token,
    is_public_path,
    verify_token,
)
from .certs import CertManager
from .host_metrics import HostMetricsCollector
from .ros_bridge import RosBridge
from .schema_registry import SchemaRegistry
from .stack_manager import DEFAULT_LOG_TAIL_LINES, MAX_LOG_TAIL_LINES, StackManager

LOGGER = logging.getLogger(__name__)
STATIC_DIR = Path(__file__).resolve().parent / "static"

# Ref: docs/REFERENCE.md#ENV-CONFIG
DEFAULT_WEB_HOST = "0.0.0.0"
# Ref: docs/REFERENCE.md#ENV-CONFIG (Control Console port; plain HTTP/WS by default, TLS opt-in)
DEFAULT_WEB_PORT = 9443
# Ref: docs/REFERENCE.md#ENV-CONFIG (TLS opt-in; default plain HTTP/WS)
DEFAULT_WEB_TLS = False
# Ref: docs/REFERENCE.md#ENV-CONFIG (Read-only Telemetry Monitor HTTP/WS port)
DEFAULT_MONITOR_PORT = 9444
# Ref: docs/REFERENCE.md#ENV-CONFIG (Read-only monitor push cadence)
MONITOR_STATUS_INTERVAL_SEC = 0.5
MONITOR_NAV_INTERVAL_SEC = 0.5
MONITOR_LOG_POLL_INTERVAL_SEC = 0.5
MONITOR_MIN_IMAGE_FPS = 1.0
MONITOR_MAX_IMAGE_FPS = 5.0
MONITOR_DEFAULT_IMAGE_TOPIC = "/camera/image/compressed"
# Why: Restrict read-only monitor camera subscriptions to approved preview topics so
# unauthenticated spectators cannot force arbitrary ROS topic subscriptions.
MONITOR_ALLOWED_IMAGE_TOPICS = frozenset({
    "/camera/image/compressed",
    "/hsv/debug/compressed",
})

_MIME_TYPES = {
    ".html": "text/html; charset=utf-8",
    ".js": "application/javascript; charset=utf-8",
    ".mjs": "application/javascript; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".json": "application/json; charset=utf-8",
    ".svg": "image/svg+xml",
    ".png": "image/png",
}

_TOKEN_ENTRY_HTML = """<!doctype html>
<html lang="zh-Hant">
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1" />
  <title>R550 操作控制台 — 驗證存取權杖</title>
  <style>
    body { font-family: system-ui, sans-serif; background: #0d1117; color: #e6edf3; display: flex; min-height: 100vh; align-items: center; justify-content: center; margin: 0; }
    .card { background: #161b22; border: 1px solid #30363d; border-radius: 12px; padding: 24px; width: min(92vw, 380px); }
    h1 { font-size: 1.15rem; margin: 0 0 10px; }
    p { font-size: 0.9rem; color: #8b949e; margin: 0 0 16px; }
    input { width: 100%; box-sizing: border-box; padding: 10px 12px; border-radius: 8px; border: 1px solid #30363d; background: #0d1117; color: #e6edf3; margin-bottom: 12px; }
    button { width: 100%; padding: 10px 14px; border-radius: 8px; border: 0; background: #238636; color: #fff; font-weight: 600; cursor: pointer; }
  </style>
</head>
<body>
  <main class="card">
    <h1>R550 操作控制台</h1>
    <p>請輸入主機端產生的存取權杖（console_token）以開啟控制台。</p>
    <form method="get" action="/">
      <input id="token-input" name="k" type="password" autocomplete="off" placeholder="輸入 console_token" required />
      <button type="submit">驗證並進入控制台</button>
    </form>
  </main>
</body>
</html>
"""


async def _parse_optional_json(request: Request) -> dict[str, Any]:
    """Parse an optional JSON object request body, returning `{}` on empty or invalid input."""
    try:
        raw = await request.body()
        if not raw:
            return {}
        parsed = json.loads(raw)
        return parsed if isinstance(parsed, dict) else {}
    except Exception:
        return {}


def _serve_static_asset(rel_path: str) -> Response:
    target = (STATIC_DIR / rel_path).resolve()
    static_root = STATIC_DIR.resolve()
    if static_root not in target.parents or not target.is_file():
        raise HTTPException(status_code=404, detail="Static asset not found")
    media = _MIME_TYPES.get(target.suffix.lower(), "application/octet-stream")
    return FileResponse(path=str(target), media_type=media)


def _install_token_redaction(token: str) -> None:
    filt = TokenRedactFilter(token)
    for name in ("", "uvicorn", "uvicorn.access", "uvicorn.error", "r550_web"):
        logging.getLogger(name).addFilter(filt)


def _parse_bool_env(name: str, default: bool = False) -> bool:
    raw = os.environ.get(name)
    if raw is None:
        return default
    return raw.strip().lower() in {"1", "true", "yes", "on"}


def create_app(
    *,
    token: str,
    cert_manager: CertManager | None = None,
    stack_manager: StackManager,
    schema_registry: SchemaRegistry,
    ros_bridge: RosBridge,
) -> FastAPI:
    """Create the FastAPI application wiring auth, REST APIs, and dual WebSockets."""
    _install_token_redaction(token)
    conn_counter = itertools.count(1)

    @asynccontextmanager
    async def lifespan(_app: FastAPI):
        if cert_manager is not None:
            cert_manager.start_monitor()
        try:
            yield
        finally:
            if cert_manager is not None:
                cert_manager.stop_monitor()

    app = FastAPI(title="R550 Control Console", lifespan=lifespan)

    @app.middleware("http")
    async def auth_middleware(request: Request, call_next: Any) -> Response:
        path = request.url.path
        if is_public_path(path):
            return await call_next(request)
        candidate = extract_token(request.query_params, request.headers)
        if not verify_token(candidate, token):
            if path == "/" and request.method == "GET":
                return HTMLResponse(
                    content=_TOKEN_ENTRY_HTML,
                    status_code=200,
                    headers={"Cache-Control": "no-store"},
                )
            return JSONResponse(
                status_code=403,
                content={"ok": False, "error": "unauthorized"},
                headers={"Cache-Control": "no-store"},
            )
        response = await call_next(request)
        if "Cache-Control" not in response.headers:
            response.headers["Cache-Control"] = "no-store"
        return response

    # ---- Public Endpoints ----

    @app.get("/ca.crt")
    async def download_ca_cert() -> FileResponse:
        if cert_manager is None:
            raise HTTPException(
                status_code=404,
                detail="TLS is disabled; CA certificate unavailable",
            )
        return FileResponse(
            path=str(cert_manager.ca_crt),
            media_type="application/x-x509-ca-cert",
            filename="r550-ca.crt",
        )

    @app.get("/api/health")
    async def health() -> dict[str, Any]:
        return {
            "status": "ok",
            "stack_running": stack_manager.is_running(),
        }

    # ---- Static Native ES Modules Frontend ----

    @app.get("/")
    async def index() -> Response:
        index_file = STATIC_DIR / "index.html"
        if not index_file.is_file():
            return HTMLResponse(
                "<!doctype html><html><body><h1>R550 Unified Web Console</h1></body></html>",
                headers={"Cache-Control": "no-store"},
            )
        return HTMLResponse(
            index_file.read_text(encoding="utf-8"),
            headers={"Cache-Control": "no-store"},
        )

    @app.get("/static/{rel_path:path}")
    async def static_asset(rel_path: str) -> Response:
        return _serve_static_asset(rel_path)

    # ---- Stack Lifecycle, Preflight, Maps, and Bags ----

    @app.get("/api/status")
    async def get_status() -> dict[str, Any]:
        snap = ros_bridge.get_status_snapshot()
        snap["stack"] = stack_manager.status()
        return snap

    @app.get("/api/preflight")
    async def get_preflight(require_devices: bool = False) -> dict[str, Any]:
        return stack_manager.preflight(require_devices=require_devices)

    @app.post("/api/stack/start")
    async def start_stack(request: Request) -> JSONResponse:
        body = await _parse_optional_json(request)
        raw_enable = body.get("enable_commands")
        if raw_enable is not None and not isinstance(raw_enable, bool):
            return JSONResponse(
                status_code=400,
                content={
                    "ok": False,
                    "error": "invalid_payload",
                    "message": "enable_commands must be a boolean",
                },
            )
        kwargs: dict[str, Any] = {
            "launch_cmd": body.get("launch_cmd"),
            "skip_preflight": body.get("skip_preflight"),
        }
        if raw_enable is not None:
            kwargs["enable_commands"] = raw_enable
        res = stack_manager.start_stack(**kwargs)
        status_code = 200 if res.get("ok") else (409 if res.get("error") == "device_occupied" else 400)
        return JSONResponse(status_code=status_code, content=res)

    @app.post("/api/stack/stop")
    async def stop_stack() -> dict[str, Any]:
        ros_bridge.supervisor.disarm_to_idle()
        return stack_manager.stop_stack()

    @app.post("/api/maps/export")
    async def export_map(request: Request) -> JSONResponse:
        body = await _parse_optional_json(request)
        name = body.get("name")
        grid = ros_bridge.get_map_raw()
        if grid is None:
            return JSONResponse(
                status_code=400,
                content={"ok": False, "error": "no_map", "message": "No /map received yet"},
            )
        res = stack_manager.export_map(name=name, grid=grid)
        return JSONResponse(status_code=200, content=res)

    @app.get("/api/maps")
    async def list_maps() -> dict[str, Any]:
        return {"items": stack_manager.list_maps()}

    @app.post("/api/bags/start")
    async def start_bag(request: Request) -> dict[str, Any]:
        body = await _parse_optional_json(request)
        return stack_manager.start_recording(name=body.get("name"), topics=body.get("topics"))

    @app.post("/api/bags/stop")
    async def stop_bag() -> dict[str, Any]:
        return stack_manager.stop_recording()

    @app.get("/api/bags")
    async def list_bags() -> dict[str, Any]:
        return {"items": stack_manager.list_bags()}

    # ---- Declarative Settings Schema & Overrides ----

    @app.get("/api/settings/schema")
    async def get_settings_schema() -> dict[str, Any]:
        groups = await asyncio.to_thread(schema_registry.enriched_schemas, ros_bridge.node)
        return {"groups": groups}

    @app.post("/api/settings/apply")
    async def apply_settings(request: Request) -> JSONResponse:
        body = await request.json()
        target_node = str(body.get("node", "")).strip()
        values = body.get("values", {})
        if not target_node or not isinstance(values, dict) or not values:
            return JSONResponse(
                status_code=400,
                content={"ok": False, "error": "invalid_payload"},
            )
        try:
            res = await asyncio.to_thread(
                schema_registry.apply_group_parameters,
                ros_bridge.node,
                target_node,
                values,
            )
            return JSONResponse(status_code=200, content=res)
        except Exception as exc:
            return JSONResponse(
                status_code=503,
                content={"ok": False, "error": "node_unavailable", "message": str(exc)},
            )

    @app.post("/api/settings/save")
    async def save_settings(request: Request) -> JSONResponse:
        body = await request.json()
        target_node = str(body.get("node", "")).strip()
        values = body.get("values", {})
        if not target_node or not isinstance(values, dict) or not values:
            return JSONResponse(status_code=400, content={"ok": False, "error": "invalid_payload"})
        res = await asyncio.to_thread(
            schema_registry.save_group_parameters,
            ros_bridge.node,
            target_node,
            values,
        )
        return JSONResponse(status_code=200, content=res)

    @app.post("/api/settings/reset")
    async def reset_settings(request: Request) -> dict[str, Any]:
        body = await _parse_optional_json(request)
        target_node = str(body.get("node", "")).strip()
        return await asyncio.to_thread(
            schema_registry.reset_parameters,
            ros_bridge.node,
            target_node,
        )

    # ---- Safety Motor Output Toggle & Mission Arm / Stop / E-STOP / Reset ----

    @app.post("/api/safety/commands")
    async def set_safety_commands(request: Request) -> JSONResponse:
        body = await _parse_optional_json(request)
        enabled = body.get("enabled")
        if not isinstance(enabled, bool):
            return JSONResponse(
                status_code=400,
                content={
                    "ok": False,
                    "error": "invalid_payload",
                    "message": "'enabled' must be a boolean",
                },
            )
        try:
            res = await asyncio.to_thread(
                schema_registry.apply_group_parameters,
                ros_bridge.node,
                "/r550_base",
                {"enable_commands": enabled},
            )
            return JSONResponse(
                status_code=200,
                content={"commands_enabled": enabled, **res},
            )
        except Exception as exc:
            return JSONResponse(
                status_code=503,
                content={"ok": False, "error": "node_unavailable", "message": str(exc)},
            )

    @app.post("/api/mission/arm")
    async def arm_mission(request: Request) -> JSONResponse:
        body = await _parse_optional_json(request)

        # Why: Reject mission arming with 409 Conflict when the safety gate reports
        # commands_enabled == False (COMMANDS_DISABLED). If no /safety/status has arrived
        # yet (e.g. offline test harness without a safety publisher), defer to /mission/set_mode.
        safety_snap = ros_bridge.get_status_snapshot().get("safety", {})
        if safety_snap and safety_snap.get("commands_enabled") is False:
            return JSONResponse(
                status_code=409,
                content={
                    "ok": False,
                    "error": "commands_disabled",
                    "message": "Motor commands are disabled (COMMANDS_DISABLED). Enable motor output before arming mission.",
                },
            )

        raw_laps = body.get("target_laps", 2)
        # Why: Python bool is a subclass of int (isinstance(True, int) is True),
        # so reject booleans explicitly before converting target_laps to int.
        if isinstance(raw_laps, bool):
            return JSONResponse(
                status_code=400,
                content={
                    "ok": False,
                    "error": "invalid_target_laps",
                    "message": "target_laps must be an integer, not a boolean.",
                },
            )
        try:
            target_laps = int(raw_laps)
        except (TypeError, ValueError):
            return JSONResponse(
                status_code=400,
                content={
                    "ok": False,
                    "error": "invalid_target_laps",
                    "message": "target_laps must be a valid integer.",
                },
            )
        direction = str(body.get("direction", "auto"))
        visual_events_enabled = bool(body.get("visual_events_enabled", False))
        strict_hold = bool(body.get("strict_hold", False))
        record_mcap = bool(body.get("record_mcap", False))

        ok, msg = ros_bridge.supervisor.arm_autonomous(
            time.monotonic(),
            strict_hold=strict_hold,
        )
        if not ok:
            return JSONResponse(status_code=409, content={"ok": False, "message": msg})

        bag_res: dict[str, Any] | None = None
        if record_mcap and not stack_manager.is_recording():
            bag_res = stack_manager.start_recording()

        req = SetMissionMode.Request(
            mode="AUTONOMOUS",
            target_laps=target_laps,
            direction=direction,
            visual_events_enabled=visual_events_enabled,
        )
        ros_bridge._publish_control(ros_bridge.supervisor.snapshot())
        try:
            resp = await ros_bridge.call_service(SetMissionMode, "/mission/set_mode", req, timeout_sec=1.5)
            return JSONResponse(
                status_code=200,
                content={
                    "ok": bool(resp.success),
                    "message": str(resp.message),
                    "strict_hold": strict_hold,
                    "bag": bag_res,
                },
            )
        except Exception as exc:
            ros_bridge.supervisor.disarm_to_idle()
            return JSONResponse(
                status_code=503,
                content={"ok": False, "message": f"/mission/set_mode failed: {exc}"},
            )

    @app.post("/api/mission/stop")
    async def stop_mission() -> dict[str, Any]:
        ros_bridge.supervisor.disarm_to_idle()
        ros_bridge._publish_control(ros_bridge.supervisor.snapshot(), force_zero=True)
        req = SetMissionMode.Request(
            mode="IDLE",
            target_laps=0,
            direction="auto",
            visual_events_enabled=False,
        )
        mission_msg = "disarmed"
        try:
            resp = await ros_bridge.call_service(SetMissionMode, "/mission/set_mode", req, timeout_sec=1.0)
            mission_msg = str(resp.message)
        except Exception as exc:
            mission_msg = f"disarmed (mission offline: {exc})"
        if stack_manager.is_recording():
            stack_manager.stop_recording()
        return {"ok": True, "message": mission_msg}

    @app.post("/api/estop")
    async def trigger_estop() -> dict[str, Any]:
        decision = ros_bridge.trigger_estop("web_estop_button")
        return {"ok": True, "control": decision}

    @app.post("/api/reset_estop")
    async def reset_estop(request: Request) -> dict[str, Any]:
        body = await _parse_optional_json(request)
        reason = str(body.get("reason", "web_reset"))

        decision = ros_bridge.supervisor.reset_estop()
        ros_bridge._publish_control(decision, force_zero=True)

        results: dict[str, Any] = {}
        try:
            resp = await ros_bridge.call_service(
                ResetEstop,
                "/safety/reset_estop",
                ResetEstop.Request(reason=reason),
                timeout_sec=1.0,
            )
            results["safety"] = {"ok": bool(resp.success), "message": str(resp.message)}
        except Exception as exc:
            results["safety"] = {"ok": False, "message": str(exc)}

        # Wait for cleared /safety/status (20 Hz) to propagate on DDS before resetting mission.
        if results["safety"].get("ok"):
            prop_deadline = time.monotonic() + 0.3
            while time.monotonic() < prop_deadline:
                safety_snap = ros_bridge.get_status_snapshot().get("safety", {})
                if safety_snap and not safety_snap.get("estop_latched") and safety_snap.get("mode") != "ESTOP":
                    break
                await asyncio.sleep(0.02)

        try:
            resp = await ros_bridge.call_service(
                ResetEstop,
                "/mission/reset_estop",
                ResetEstop.Request(reason=reason),
                timeout_sec=1.0,
            )
            results["mission"] = {"ok": bool(resp.success), "message": str(resp.message)}
        except Exception as exc:
            results["mission"] = {"ok": False, "message": str(exc)}

        return {"ok": True, "results": results, "control": decision}

    # ---- VLM Sidecar Proxy ----

    @app.get("/api/vlm/history")
    async def vlm_history() -> dict[str, Any]:
        rev, items = ros_bridge.get_vlm_history()
        return {"rev": rev, "items": items}

    @app.post("/api/vlm/params")
    async def vlm_update_params(request: Request) -> JSONResponse:
        values = await request.json()
        if not isinstance(values, dict) or not values:
            return JSONResponse(status_code=400, content={"ok": False, "error": "invalid_payload"})
        schemas = schema_registry.discover()
        fields = next((g["fields"] for g in schemas if g["node"] == "/r550_vlm"), None)
        try:
            res = await asyncio.to_thread(
                schema_registry.apply_parameters,
                ros_bridge.node,
                "/r550_vlm",
                values,
                schema_fields=fields,
            )
            return JSONResponse(status_code=200, content=res)
        except Exception as exc:
            return JSONResponse(
                status_code=200,
                content={"ok": False, "error": "vlm_offline", "message": str(exc)},
            )

    @app.post("/api/vlm/unload")
    async def vlm_unload_model() -> dict[str, Any]:
        try:
            resp = await ros_bridge.call_service(
                Trigger,
                "/vlm/unload_model",
                Trigger.Request(),
                timeout_sec=2.0,
            )
            return {"ok": bool(resp.success), "message": str(resp.message)}
        except Exception as exc:
            return {"ok": False, "message": f"VLM sidecar unavailable: {exc}"}

    # ---- High-Priority Control WebSocket ----

    @app.websocket("/ws/control")
    async def ws_control(websocket: WebSocket) -> None:
        candidate = extract_token(websocket.query_params, websocket.headers)
        if not verify_token(candidate, token):
            await websocket.close(code=1008)
            return
        await websocket.accept()
        conn_id = next(conn_counter)
        ros_bridge.supervisor.on_connect(conn_id, time.monotonic())
        try:
            while True:
                raw = await websocket.receive_text()
                msg = json.loads(raw)
                mtype = str(msg.get("type", "ping"))
                client_ts = msg.get("ts")
                if mtype == "estop":
                    decision = ros_bridge.trigger_estop("ws_estop")
                elif mtype == "stop":
                    decision = ros_bridge.handle_ws_stop(conn_id)
                elif mtype == "teleop" or (mtype == "ping" and msg.get("mode") == "TELEOP"):
                    decision = ros_bridge.handle_ws_teleop(
                        conn_id,
                        msg.get("action"),
                        speed=msg.get("speed"),
                        turn_radius=msg.get("turn_radius"),
                        vx=msg.get("vx"),
                        wz=msg.get("wz"),
                    )
                elif mtype == "heartbeat":
                    strict = msg.get("strict_hold")
                    holding = msg.get("holding")
                    decision = ros_bridge.handle_ws_heartbeat(
                        conn_id,
                        strict_hold=bool(strict) if strict is not None else None,
                        holding=bool(holding) if holding is not None else None,
                    )
                else:
                    decision = ros_bridge.handle_ws_ping(conn_id)
                await websocket.send_text(
                    json.dumps(
                        {
                            "type": "pong",
                            "ts": client_ts,
                            "server_ts": time.monotonic() * 1000.0,
                            "control": decision,
                        }
                    )
                )
        except WebSocketDisconnect:
            pass
        except Exception as exc:
            LOGGER.debug("Control WS closed: %s", exc)
        finally:
            ros_bridge.handle_ws_disconnect(conn_id)

    # ---- On-Demand Throttled Telemetry & Preview WebSocket ----

    @app.websocket("/ws/telemetry")
    async def ws_telemetry(websocket: WebSocket) -> None:
        candidate = extract_token(websocket.query_params, websocket.headers)
        if not verify_token(candidate, token):
            await websocket.close(code=1008)
            return
        await websocket.accept()

        subs: set[str] = {"status"}
        image_topic = "/camera/image/compressed"
        watched_topic: str | None = None
        image_fps = 5.0
        last_img_seq = 0
        last_img_sent = 0.0
        last_status_sent = 0.0
        last_nav_sent = 0.0
        last_map_rev = -1
        last_vlm_rev = -1

        def _update_watch(new_subs: set[str], new_topic: str) -> None:
            nonlocal watched_topic
            wants_img = ("camera" in new_subs or "preview" in new_subs) and bool(new_topic)
            desired = new_topic if wants_img else None
            if desired != watched_topic:
                if watched_topic:
                    ros_bridge.unregister_image_watch(watched_topic)
                if desired:
                    ros_bridge.register_image_watch(desired)
                watched_topic = desired

        try:
            while True:
                try:
                    raw = await asyncio.wait_for(websocket.receive_text(), timeout=0.05)
                    msg = json.loads(raw)
                    if msg.get("type") == "subscribe":
                        new_subs = {str(s) for s in msg.get("streams", ["status"])}
                        new_topic = str(msg.get("image_topic", image_topic)).strip()
                        req_fps = float(msg.get("image_fps", image_fps))
                        image_fps = max(0.5, min(15.0, req_fps))
                        subs = new_subs
                        image_topic = new_topic
                        last_map_rev = -1
                        _update_watch(subs, image_topic)
                except asyncio.TimeoutError:
                    pass

                now = time.monotonic()
                if "status" in subs and (now - last_status_sent) >= 0.1:
                    last_status_sent = now
                    status_snap = ros_bridge.get_status_snapshot()
                    status_snap["stack"] = stack_manager.status()
                    await websocket.send_text(json.dumps({"type": "status", **status_snap}))

                if any(k in subs for k in ("map", "scan", "path")) and (now - last_nav_sent) >= 0.2:
                    last_nav_sent = now
                    nav_snap = ros_bridge.get_nav_snapshot(last_map_rev=last_map_rev)
                    last_map_rev = nav_snap["map_rev"]
                    await websocket.send_text(json.dumps(nav_snap))

                if "vlm" in subs:
                    vlm_rev, vlm_items = ros_bridge.get_vlm_history()
                    if vlm_rev != last_vlm_rev:
                        last_vlm_rev = vlm_rev
                        await websocket.send_text(
                            json.dumps({"type": "vlm", "rev": vlm_rev, "items": vlm_items})
                        )

                if watched_topic and (now - last_img_sent) >= (1.0 / image_fps):
                    img_frame = ros_bridge.get_latest_image(watched_topic, last_seq=last_img_seq)
                    if img_frame is not None:
                        last_img_seq = img_frame["seq"]
                        last_img_sent = now
                        await websocket.send_text(json.dumps(img_frame))
        except WebSocketDisconnect:
            pass
        except Exception as exc:
            LOGGER.debug("Telemetry WS closed: %s", exc)
        finally:
            if watched_topic:
                ros_bridge.unregister_image_watch(watched_topic)

    return app


def create_monitor_app(
    *,
    stack_manager: StackManager,
    ros_bridge: RosBridge,
    host_metrics: HostMetricsCollector | None = None,
) -> FastAPI:
    """Create the read-only Telemetry Monitor FastAPI app (:9444).

    Why: Served over plain HTTP/WS without console_token and without any /ws/control
    or mutating REST routes so spectators/debuggers can never preempt :9443 control
    heartbeat or trigger ESTOP on disconnect.
    """
    collector = host_metrics or HostMetricsCollector()
    app = FastAPI(title="R550 Telemetry Monitor")

    def _build_monitor_status() -> dict[str, Any]:
        snap = ros_bridge.get_status_snapshot()
        snap["stack"] = stack_manager.status()
        ros_health = (
            ros_bridge.get_ros_health_snapshot()
            if hasattr(ros_bridge, "get_ros_health_snapshot")
            else {"status": "UNKNOWN", "node_count": 0, "nodes": [], "diagnostics": []}
        )
        return {
            "status": snap,
            "host": collector.collect(),
            "ros_health": ros_health,
        }

    @app.get("/")
    async def monitor_index() -> Response:
        monitor_file = STATIC_DIR / "monitor.html"
        if not monitor_file.is_file():
            return HTMLResponse(
                "<!doctype html><html><body><h1>R550 Telemetry Monitor</h1></body></html>",
                headers={"Cache-Control": "no-store"},
            )
        return HTMLResponse(
            monitor_file.read_text(encoding="utf-8"),
            headers={"Cache-Control": "no-store"},
        )

    @app.get("/static/{rel_path:path}")
    async def monitor_static_asset(rel_path: str) -> Response:
        return _serve_static_asset(rel_path)

    @app.get("/api/health")
    async def monitor_health() -> JSONResponse:
        return JSONResponse(
            content={
                "status": "ok",
                "role": "monitor",
                "stack_running": stack_manager.is_running(),
            },
            headers={"Cache-Control": "no-store"},
        )

    @app.get("/api/monitor/snapshot")
    async def monitor_snapshot() -> JSONResponse:
        payload = await asyncio.to_thread(_build_monitor_status)
        return JSONResponse(content=payload, headers={"Cache-Control": "no-store"})

    @app.get("/api/monitor/map")
    async def monitor_map() -> JSONResponse:
        nav_snap = ros_bridge.get_nav_snapshot(last_map_rev=-1)
        return JSONResponse(content=nav_snap, headers={"Cache-Control": "no-store"})

    @app.get("/api/monitor/logs")
    async def monitor_logs(lines: int = DEFAULT_LOG_TAIL_LINES) -> JSONResponse:
        clamped = max(1, min(MAX_LOG_TAIL_LINES, lines))
        payload = await asyncio.to_thread(stack_manager.read_stack_log_tail, max_lines=clamped)
        return JSONResponse(content=payload, headers={"Cache-Control": "no-store"})

    @app.websocket("/ws/monitor")
    async def ws_monitor(websocket: WebSocket) -> None:
        # Why: Read-only monitor WS accepts connections without console_token and
        # never notifies ControlSupervisor on connect/disconnect.
        await websocket.accept()
        subs: set[str] = {"status", "map", "scan", "path", "vlm", "logs"}
        image_topic: str = MONITOR_DEFAULT_IMAGE_TOPIC
        watched_topic: str | None = None
        image_fps: float = 2.0
        log_lines: int = DEFAULT_LOG_TAIL_LINES
        last_img_seq = 0
        last_img_sent = 0.0
        last_status_sent = 0.0
        last_nav_sent = 0.0
        last_log_poll = 0.0
        last_log_sig: tuple[bool, int, float | None] | None = None
        last_map_rev = -1
        last_vlm_rev = -1

        def _update_watch(new_subs: set[str], new_topic: str | None) -> None:
            nonlocal watched_topic, last_img_seq
            wants_img = "camera" in new_subs and new_topic in MONITOR_ALLOWED_IMAGE_TOPICS
            desired = new_topic if wants_img else None
            if desired != watched_topic:
                if watched_topic:
                    ros_bridge.unregister_image_watch(watched_topic)
                if desired:
                    ros_bridge.register_image_watch(desired)
                watched_topic = desired
                last_img_seq = 0

        try:
            while True:
                try:
                    raw = await asyncio.wait_for(websocket.receive_text(), timeout=0.05)
                    msg = json.loads(raw)
                    if isinstance(msg, dict) and msg.get("type") == "subscribe":
                        raw_streams = msg.get("streams")
                        if isinstance(raw_streams, list):
                            subs = {str(s) for s in raw_streams}
                            last_map_rev = -1
                            last_log_sig = None
                        if "image_topic" in msg:
                            cand_topic = str(msg.get("image_topic", "")).strip()
                            image_topic = cand_topic if cand_topic in MONITOR_ALLOWED_IMAGE_TOPICS else ""
                        if "image_fps" in msg:
                            raw_fps = msg.get("image_fps")
                            if isinstance(raw_fps, (int, float)) and not isinstance(raw_fps, bool):
                                fps_val = float(raw_fps)
                                if math.isfinite(fps_val):
                                    image_fps = max(MONITOR_MIN_IMAGE_FPS, min(MONITOR_MAX_IMAGE_FPS, fps_val))
                        if "log_lines" in msg:
                            raw_lines = msg.get("log_lines")
                            if isinstance(raw_lines, int) and not isinstance(raw_lines, bool):
                                log_lines = max(1, min(MAX_LOG_TAIL_LINES, raw_lines))
                        _update_watch(subs, image_topic)
                except asyncio.TimeoutError:
                    pass
                except (ValueError, TypeError):
                    pass

                now = time.monotonic()
                if "status" in subs and (now - last_status_sent) >= MONITOR_STATUS_INTERVAL_SEC:
                    last_status_sent = now
                    payload = await asyncio.to_thread(_build_monitor_status)
                    await websocket.send_text(json.dumps({"type": "status", **payload}))

                if any(k in subs for k in ("map", "scan", "path", "nav")) and (now - last_nav_sent) >= MONITOR_NAV_INTERVAL_SEC:
                    last_nav_sent = now
                    nav_snap = ros_bridge.get_nav_snapshot(last_map_rev=last_map_rev)
                    last_map_rev = nav_snap["map_rev"]
                    await websocket.send_text(json.dumps(nav_snap))

                if "vlm" in subs:
                    vlm_rev, vlm_items = ros_bridge.get_vlm_history()
                    if vlm_rev != last_vlm_rev:
                        last_vlm_rev = vlm_rev
                        await websocket.send_text(
                            json.dumps({"type": "vlm", "rev": vlm_rev, "items": vlm_items})
                        )

                if "logs" in subs and (now - last_log_poll) >= MONITOR_LOG_POLL_INTERVAL_SEC:
                    last_log_poll = now
                    log_payload = await asyncio.to_thread(
                        stack_manager.read_stack_log_tail,
                        max_lines=log_lines,
                    )
                    sig = (
                        bool(log_payload.get("exists")),
                        int(log_payload.get("size_bytes", 0)),
                        log_payload.get("mtime"),
                    )
                    if sig != last_log_sig:
                        last_log_sig = sig
                        await websocket.send_text(json.dumps({"type": "logs", **log_payload}))

                if watched_topic and (now - last_img_sent) >= (1.0 / image_fps):
                    img_frame = ros_bridge.get_latest_image(watched_topic, last_seq=last_img_seq)
                    if img_frame is not None:
                        last_img_seq = img_frame["seq"]
                        last_img_sent = now
                        await websocket.send_text(json.dumps(img_frame))
        except WebSocketDisconnect:
            pass
        except Exception as exc:
            LOGGER.debug("Monitor WS closed: %s", exc)
        finally:
            if watched_topic:
                ros_bridge.unregister_image_watch(watched_topic)

    return app


async def _serve_dual(console_server: uvicorn.Server, monitor_server: uvicorn.Server) -> None:
    """Run :9443 Control Console and :9444 Telemetry Monitor in one asyncio loop."""
    tasks = [
        asyncio.create_task(console_server.serve()),
        asyncio.create_task(monitor_server.serve()),
    ]
    done, pending = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
    # Why: If either server exits or receives a shutdown signal, signal the sibling
    # server to exit cleanly so the shared process never hangs half-alive.
    console_server.should_exit = True
    monitor_server.should_exit = True
    for task in pending:
        await task
    for task in done:
        exc = task.exception()
        if exc is not None:
            raise exc


def _parse_args(args: list[str] | None = None) -> tuple[argparse.Namespace, list[str]]:
    parser = argparse.ArgumentParser(
        prog="web_console",
        description="R550 Control Console (:9443) & Telemetry Monitor (:9444)",
    )
    parser.add_argument(
        "--host",
        default=os.environ.get("R550_WEB_HOST", DEFAULT_WEB_HOST),
        help="Bind host address (default: R550_WEB_HOST or 0.0.0.0)",
    )
    parser.add_argument(
        "--port",
        type=int,
        default=int(os.environ.get("R550_WEB_PORT", str(DEFAULT_WEB_PORT))),
        help="Control Console listen port (default: R550_WEB_PORT or 9443)",
    )
    parser.add_argument(
        "--tls",
        action="store_true",
        default=_parse_bool_env("R550_WEB_TLS", DEFAULT_WEB_TLS),
        help="Enable HTTPS/WSS on Control Console port (default: R550_WEB_TLS or false)",
    )
    parser.add_argument(
        "--monitor-port",
        type=int,
        default=int(os.environ.get("R550_MONITOR_PORT", str(DEFAULT_MONITOR_PORT))),
        help="Telemetry Monitor HTTP/WS listen port (default: R550_MONITOR_PORT or 9444)",
    )
    parser.add_argument(
        "--var-dir",
        default=os.environ.get("R550_VAR_DIR", "/srv/projects/var"),
        help="Persistent runtime var directory (default: R550_VAR_DIR or /srv/projects/var)",
    )
    parser.add_argument(
        "--ws-dir",
        default=os.environ.get("R550_WS_DIR", "/srv/projects/ws"),
        help="Sibling runtime workspace directory (default: R550_WS_DIR or /srv/projects/ws)",
    )
    return parser.parse_known_args(args)


def main(args: list[str] | None = None) -> int:
    """Entry point for `ros2 run r550_web web_console`."""
    parsed, ros_args = _parse_args(args)
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    )
    port = int(parsed.port)
    monitor_port = int(parsed.monitor_port)
    host = str(parsed.host)
    tls = bool(parsed.tls)
    var_dir = Path(parsed.var_dir)
    ws_dir = Path(parsed.ws_dir)

    certs_dir = var_dir / "certs"
    token = ensure_token(certs_dir)
    _install_token_redaction(token)
    cert_manager = CertManager(certs_dir) if tls else None
    stack_manager = StackManager(ws_dir=ws_dir, var_dir=var_dir)
    schema_registry = SchemaRegistry(var_dir=var_dir)
    host_metrics = HostMetricsCollector()

    rclpy.init(args=ros_args)
    ros_bridge = RosBridge()
    ros_bridge.start_spinner()

    if stack_manager.autostart:
        res = stack_manager.start_stack()
        if not res.get("ok"):
            LOGGER.warning("R550_AUTOSTART_STACK failed: %s", res.get("message"))

    app = create_app(
        token=token,
        cert_manager=cert_manager,
        stack_manager=stack_manager,
        schema_registry=schema_registry,
        ros_bridge=ros_bridge,
    )
    monitor_app = create_monitor_app(
        stack_manager=stack_manager,
        ros_bridge=ros_bridge,
        host_metrics=host_metrics,
    )

    scheme = "https" if tls else "http"
    LOGGER.info(
        "R550 Control Console listening on %s://%s:%d (get token: cat %s/console_token)",
        scheme,
        host,
        port,
        certs_dir,
    )
    LOGGER.info(
        "R550 Telemetry Monitor listening on http://%s:%d (read-only, no token)",
        host,
        monitor_port,
    )

    console_kwargs: dict[str, Any] = {
        "host": host,
        "port": port,
        "log_level": "info",
    }
    if cert_manager is not None:
        console_kwargs["ssl_context_factory"] = lambda _cfg, _default: cert_manager.ssl_context

    console_config = uvicorn.Config(app, **console_kwargs)
    monitor_config = uvicorn.Config(
        monitor_app,
        host=host,
        port=monitor_port,
        log_level="info",
    )
    console_server = uvicorn.Server(console_config)
    monitor_server = uvicorn.Server(monitor_config)
    try:
        asyncio.run(_serve_dual(console_server, monitor_server))
    finally:
        stack_manager.close()
        ros_bridge.close()
        ros_bridge.node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
