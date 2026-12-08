"""FastAPI + Uvicorn TLS server for R550 Unified Web Console (:9443)."""

from __future__ import annotations

import argparse
import asyncio
from contextlib import asynccontextmanager
import itertools
import json
import logging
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
from .ros_bridge import RosBridge
from .schema_registry import SchemaRegistry
from .stack_manager import StackManager

LOGGER = logging.getLogger(__name__)
STATIC_DIR = Path(__file__).resolve().parent / "static"

_MIME_TYPES = {
    ".html": "text/html; charset=utf-8",
    ".js": "application/javascript; charset=utf-8",
    ".mjs": "application/javascript; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".json": "application/json; charset=utf-8",
    ".svg": "image/svg+xml",
    ".png": "image/png",
}


def _install_token_redaction(token: str) -> None:
    filt = TokenRedactFilter(token)
    for name in ("", "uvicorn", "uvicorn.access", "uvicorn.error", "r550_web"):
        logging.getLogger(name).addFilter(filt)


def create_app(
    *,
    token: str,
    cert_manager: CertManager,
    stack_manager: StackManager,
    schema_registry: SchemaRegistry,
    ros_bridge: RosBridge,
) -> FastAPI:
    """Create the FastAPI application wiring auth, REST APIs, and dual WebSockets."""
    _install_token_redaction(token)
    conn_counter = itertools.count(1)

    @asynccontextmanager
    async def lifespan(_app: FastAPI):
        cert_manager.start_monitor()
        try:
            yield
        finally:
            cert_manager.stop_monitor()

    app = FastAPI(title="R550 Unified Web Console", lifespan=lifespan)

    @app.middleware("http")
    async def auth_middleware(request: Request, call_next: Any) -> Response:
        path = request.url.path
        if is_public_path(path):
            return await call_next(request)
        candidate = extract_token(request.query_params, request.headers)
        if not verify_token(candidate, token):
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
        target = (STATIC_DIR / rel_path).resolve()
        static_root = STATIC_DIR.resolve()
        if static_root not in target.parents or not target.is_file():
            raise HTTPException(status_code=404, detail="Static asset not found")
        media = _MIME_TYPES.get(target.suffix.lower(), "application/octet-stream")
        return FileResponse(path=str(target), media_type=media)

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
        body: dict[str, Any] = {}
        try:
            raw = await request.body()
            if raw:
                body = json.loads(raw)
        except Exception:
            body = {}
        res = stack_manager.start_stack(
            launch_cmd=body.get("launch_cmd"),
            skip_preflight=body.get("skip_preflight"),
        )
        status_code = 200 if res.get("ok") else (409 if res.get("error") == "device_occupied" else 400)
        return JSONResponse(status_code=status_code, content=res)

    @app.post("/api/stack/stop")
    async def stop_stack() -> dict[str, Any]:
        ros_bridge.supervisor.disarm_to_idle()
        return stack_manager.stop_stack()

    @app.post("/api/maps/export")
    async def export_map(request: Request) -> JSONResponse:
        name = None
        try:
            raw = await request.body()
            if raw:
                name = json.loads(raw).get("name")
        except Exception:
            pass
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
        body: dict[str, Any] = {}
        try:
            raw = await request.body()
            if raw:
                body = json.loads(raw)
        except Exception:
            body = {}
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
        schemas = schema_registry.discover()
        fields = next((g["fields"] for g in schemas if g["node"] == target_node), None)
        try:
            res = await asyncio.to_thread(
                schema_registry.apply_parameters,
                ros_bridge.node,
                target_node,
                values,
                schema_fields=fields,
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
        schemas = schema_registry.discover()
        fields = next((g["fields"] for g in schemas if g["node"] == target_node), None)
        apply_res: dict[str, Any] = {"ok": False, "skipped": True}
        try:
            apply_res = await asyncio.to_thread(
                schema_registry.apply_parameters,
                ros_bridge.node,
                target_node,
                values,
                schema_fields=fields,
                timeout_sec=0.8,
            )
        except Exception as exc:
            apply_res = {"ok": False, "message": str(exc)}
        path = schema_registry.overrides.save_node_params(target_node, values)
        return JSONResponse(
            status_code=200,
            content={"ok": True, "overrides_path": str(path), "apply": apply_res},
        )

    @app.post("/api/settings/reset")
    async def reset_settings(request: Request) -> dict[str, Any]:
        body: dict[str, Any] = {}
        try:
            raw = await request.body()
            if raw:
                body = json.loads(raw)
        except Exception:
            body = {}
        target_node = str(body.get("node", "")).strip()
        if target_node:
            removed = schema_registry.overrides.reset_node(target_node)
            return {"ok": True, "node": target_node, "removed": removed}
        schema_registry.overrides.reset_all()
        return {"ok": True, "reset_all": True}

    # ---- Mission Arm / Stop / E-STOP / Reset ----

    @app.post("/api/mission/arm")
    async def arm_mission(request: Request) -> JSONResponse:
        body: dict[str, Any] = {}
        try:
            raw = await request.body()
            if raw:
                body = json.loads(raw)
        except Exception:
            body = {}

        target_laps = int(body.get("target_laps", 2))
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
        reason = "web_reset"
        try:
            raw = await request.body()
            if raw:
                reason = str(json.loads(raw).get("reason", reason))
        except Exception:
            pass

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
                elif mtype == "teleop" or (mtype == "ping" and msg.get("mode") == "TELEOP"):
                    decision = ros_bridge.handle_ws_teleop(
                        conn_id,
                        msg.get("action", "stop"),
                        speed=msg.get("speed"),
                        turn_radius=msg.get("turn_radius"),
                    )
                else:
                    strict = msg.get("strict_hold")
                    decision = ros_bridge.handle_ws_heartbeat(
                        conn_id,
                        strict_hold=bool(strict) if strict is not None else None,
                    )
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


def _parse_args(args: list[str] | None = None) -> tuple[argparse.Namespace, list[str]]:
    parser = argparse.ArgumentParser(
        prog="web_console",
        description="R550 Unified Web Console (:9443)",
    )
    parser.add_argument(
        "--host",
        default=os.environ.get("R550_WEB_HOST", "0.0.0.0"),
        help="Bind host address (default: R550_WEB_HOST or 0.0.0.0)",
    )
    parser.add_argument(
        "--port",
        type=int,
        default=int(os.environ.get("R550_WEB_PORT", "9443")),
        help="HTTPS/WSS listen port (default: R550_WEB_PORT or 9443)",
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
    host = str(parsed.host)
    var_dir = Path(parsed.var_dir)
    ws_dir = Path(parsed.ws_dir)

    certs_dir = var_dir / "certs"
    token = ensure_token(certs_dir)
    _install_token_redaction(token)
    cert_manager = CertManager(certs_dir)
    stack_manager = StackManager(ws_dir=ws_dir, var_dir=var_dir)
    schema_registry = SchemaRegistry(var_dir=var_dir)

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

    LOGGER.info(
        "R550 Unified Web Console listening on https://%s:%d (token stored in %s/console_token)",
        host,
        port,
        certs_dir,
    )

    config = uvicorn.Config(
        app,
        host=host,
        port=port,
        log_level="info",
        ssl_context_factory=lambda _cfg, _default: cert_manager.ssl_context,
    )
    server = uvicorn.Server(config)
    try:
        server.run()
    finally:
        stack_manager.close()
        ros_bridge.close()
        ros_bridge.node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
