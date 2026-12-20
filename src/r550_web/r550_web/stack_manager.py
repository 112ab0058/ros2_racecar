"""Self-contained system preflight, process-group stack lifecycle, map export, and MCAP bags."""

from __future__ import annotations

from collections.abc import Callable, Sequence
from datetime import datetime, timezone
import json
import logging
import os
from pathlib import Path
import pwd
import re
import shlex
import shutil
import signal
import subprocess
import threading
from typing import Any

import yaml

LOGGER = logging.getLogger(__name__)

DEFAULT_DEVICES = (
    "/dev/serial/by-id/usb-WCH.CN_USB_Single_Serial_0002-if00",
    "/dev/serial/by-id/usb-WCH.CN_USB_Single_Serial_0001-if00",
    "/dev/video0",
)
VAR_SUBDIRS = ("certs", "config", "maps", "bags", "logs")
DEFAULT_REAL_LAUNCH = ("ros2", "launch", "r550_bringup", "real_stack.launch.py")
DEFAULT_SIM_LAUNCH = ("ros2", "launch", "r550_bringup", "sim_stack.launch.py")
# Ref: docs/REFERENCE.md#HW-STEER (CLI launch keeps enable_commands=false; web-console launch enables motor output by default unless overridden)
WEB_DEFAULT_ENABLE_COMMANDS = True
DEFAULT_LOG_TAIL_LINES = 120
MAX_LOG_TAIL_LINES = 500
DEFAULT_LOG_TAIL_BYTES = 32768


def _default_user() -> str:
    env_user = os.environ.get("USER", "").strip()
    if env_user:
        return env_user
    try:
        return pwd.getpwuid(os.getuid()).pw_name
    except KeyError:
        return str(os.getuid())


def check_linger(user: str) -> dict[str, Any]:
    """Check whether systemd-logind linger is enabled for `user`."""
    exe = shutil.which("loginctl")
    if not exe:
        return {
            "ok": False,
            "status": "unavailable",
            "user": user,
            "detail": "loginctl not found",
        }
    res = subprocess.run(
        [exe, "show-user", user, "-p", "Linger"],
        capture_output=True,
        text=True,
    )
    out = res.stdout.strip()
    err = res.stderr.strip()
    if res.returncode != 0:
        return {
            "ok": False,
            "status": "error",
            "user": user,
            "detail": err or out or f"exit {res.returncode}",
        }
    enabled = any(line.strip() == "Linger=yes" for line in out.splitlines())
    return {
        "ok": enabled,
        "status": "yes" if enabled else "no",
        "user": user,
        "detail": out,
    }


def check_wifi_power_save(sys_class_net: Path) -> dict[str, Any]:
    """Check Wi-Fi power_save state for wireless interfaces under `sys_class_net`."""
    ifaces: list[str] = []
    if sys_class_net.is_dir():
        for entry in sorted(sys_class_net.iterdir()):
            if (entry / "wireless").is_dir():
                ifaces.append(entry.name)

    if not ifaces:
        return {"ok": True, "status": "not_applicable", "interfaces": {}}

    iw_exe = shutil.which("iw")
    if not iw_exe:
        return {
            "ok": False,
            "status": "unavailable",
            "interfaces": {iface: "iw not found" for iface in ifaces},
        }

    results: dict[str, str] = {}
    all_ok = True
    for iface in ifaces:
        res = subprocess.run(
            [iw_exe, "dev", iface, "get", "power_save"],
            capture_output=True,
            text=True,
        )
        text = (res.stdout + "\n" + res.stderr).strip()
        if res.returncode != 0:
            results[iface] = f"error: {text}"
            all_ok = False
            continue
        match = re.search(r"Power save:\s*(\S+)", text, re.IGNORECASE)
        state = match.group(1).lower() if match else f"unknown ({text})"
        results[iface] = state
        if state != "off":
            all_ok = False

    return {
        "ok": all_ok,
        "status": "off" if all_ok else "on_or_error",
        "interfaces": results,
    }


def _read_comm(pid_dir: Path) -> str:
    try:
        return (pid_dir / "comm").read_text(encoding="utf-8", errors="replace").strip()
    except OSError:
        return "unknown"


def _scan_proc_fds(proc_root: Path, targets: list[Path]) -> dict[str, list[dict[str, Any]]]:
    """Scan `<proc_root>/<pid>/fd/*` symlinks for open handles matching `targets`."""
    resolved_targets: dict[str, set[str]] = {}
    for dev in targets:
        raw = os.path.abspath(str(dev))
        real = os.path.realpath(raw)
        resolved_targets[str(dev)] = {raw, real}

    occupants: dict[str, list[dict[str, Any]]] = {str(dev): [] for dev in targets}
    if not proc_root.is_dir():
        return occupants

    self_pid = str(os.getpid())
    for pid_dir in proc_root.iterdir():
        if not pid_dir.name.isdigit() or pid_dir.name == self_pid:
            continue
        fd_dir = pid_dir / "fd"
        try:
            fd_entries = list(fd_dir.iterdir())
        except OSError:
            continue
        comm = None
        for fd_entry in fd_entries:
            try:
                link_target = os.readlink(fd_entry)
            except OSError:
                continue
            cleaned = link_target.removesuffix(" (deleted)")
            cleaned_real = os.path.realpath(cleaned)
            for dev_key, candidate_paths in resolved_targets.items():
                if cleaned in candidate_paths or cleaned_real in candidate_paths:
                    if comm is None:
                        comm = _read_comm(pid_dir)
                    occupants[dev_key].append(
                        {
                            "pid": int(pid_dir.name),
                            "command": comm,
                            "fd": fd_entry.name,
                            "target": link_target,
                        }
                    )
    return occupants


def check_devices(
    proc_root: Path,
    devices: Sequence[str],
    require_devices: bool = False,
) -> dict[str, Any]:
    """Check whether target device paths exist and whether any process holds them open."""
    target_paths = [Path(d) for d in devices]
    occupants = _scan_proc_fds(proc_root, target_paths)
    items: list[dict[str, Any]] = []
    ok = True
    for raw in devices:
        exists = os.path.exists(raw)
        holders = occupants[raw]
        if holders:
            ok = False
        if require_devices and not exists:
            ok = False
        items.append(
            {
                "path": raw,
                "realpath": os.path.realpath(raw),
                "exists": exists,
                "occupied_by": holders,
            }
        )
    return {"ok": ok, "items": items}


def run_preflight(
    user: str | None = None,
    proc_root: Path = Path("/proc"),
    sys_class_net: Path = Path("/sys/class/net"),
    devices: Sequence[str] = DEFAULT_DEVICES,
    require_devices: bool = False,
) -> dict[str, Any]:
    """Execute host & device preflight checks without opening target hardware."""
    target_user = user or _default_user()
    linger = check_linger(target_user)
    wifi = check_wifi_power_save(sys_class_net)
    dev_report = check_devices(proc_root, devices, require_devices=require_devices)
    overall_ok = bool(linger["ok"] and wifi["ok"] and dev_report["ok"])
    return {
        "ok": overall_ok,
        "linger": linger,
        "wifi_power_save": wifi,
        "devices": dev_report,
    }


def read_build_info(ws_dir: str | Path) -> dict[str, Any]:
    """Read `<ws_dir>/BUILD_INFO.json` written by workspace staging/build."""
    path = Path(ws_dir) / "BUILD_INFO.json"
    if not path.is_file():
        return {"available": False, "path": str(path)}
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        if not isinstance(data, dict):
            return {"available": False, "path": str(path), "error": "invalid_json_type"}
        return {"available": True, **data}
    except (OSError, ValueError) as exc:
        return {"available": False, "path": str(path), "error": str(exc)}


def _sanitize_name(raw: str | None, prefix: str) -> str:
    stamp = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S")
    if not raw:
        return f"{prefix}_{stamp}"
    cleaned = re.sub(r"[^A-Za-z0-9_.-]+", "_", raw.strip()).strip("._")
    return cleaned or f"{prefix}_{stamp}"


def _pgid_alive(pgid: int) -> bool:
    """Return True if any non-zombie process still belongs to `pgid`."""
    proc_root = Path("/proc")
    if not proc_root.is_dir():
        try:
            os.killpg(pgid, 0)
            return True
        except ProcessLookupError:
            return False
    for entry in proc_root.iterdir():
        if not entry.name.isdigit():
            continue
        try:
            stat_text = (entry / "stat").read_text(encoding="utf-8", errors="replace")
            rparen = stat_text.rfind(")")
            if rparen == -1:
                continue
            fields = stat_text[rparen + 2 :].split()
            if len(fields) >= 3:
                state = fields[0]
                proc_pgid = int(fields[2])
                if proc_pgid == pgid and state != "Z":
                    return True
        except (OSError, ValueError):
            continue
    return False


def _terminate_process_group(
    proc: subprocess.Popen[Any],
    *,
    first_signal: signal.Signals = signal.SIGTERM,
    timeout_sec: float = 5.0,
) -> None:
    try:
        pgid = os.getpgid(proc.pid)
    except ProcessLookupError:
        return

    try:
        os.killpg(pgid, first_signal)
    except ProcessLookupError:
        return

    try:
        proc.wait(timeout=timeout_sec)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(pgid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        proc.wait(timeout=2.0)
        return

    # Give non-leader descendants in the process group a brief grace period, then SIGKILL stragglers.
    import time
    deadline = time.monotonic() + min(0.5, timeout_sec)
    while _pgid_alive(pgid) and time.monotonic() < deadline:
        time.sleep(0.02)
    if _pgid_alive(pgid):
        try:
            os.killpg(pgid, signal.SIGKILL)
        except ProcessLookupError:
            pass


class StackManager:
    """Manages ROS stack process-group lifecycle, preflight, maps, and MCAP bags."""

    def __init__(
        self,
        *,
        ws_dir: str | Path | None = None,
        var_dir: str | Path | None = None,
        launch_cmd: Sequence[str] | str | None = None,
        autostart: bool | None = None,
        sim_mode: bool | None = None,
        devices: Sequence[str] | None = None,
        proc_root: str | Path = Path("/proc"),
        sys_class_net: str | Path = Path("/sys/class/net"),
        user: str | None = None,
        bag_cmd_builder: Callable[[Path, list[str] | None], list[str]] | None = None,
    ) -> None:
        self.ws_dir = Path(ws_dir or os.environ.get("R550_WS_DIR", "/srv/projects/ws"))
        self.var_dir = Path(var_dir or os.environ.get("R550_VAR_DIR", "/srv/projects/var"))
        for sub in VAR_SUBDIRS:
            (self.var_dir / sub).mkdir(parents=True, exist_ok=True)

        if launch_cmd is None:
            env_cmd = os.environ.get("R550_STACK_LAUNCH_CMD", "").strip()
            if env_cmd:
                self.launch_cmd = shlex.split(env_cmd)
            else:
                env_sim = os.environ.get("R550_SIM_MODE", "false").lower() in ("1", "true", "yes")
                self.launch_cmd = list(DEFAULT_SIM_LAUNCH if env_sim else DEFAULT_REAL_LAUNCH)
        elif isinstance(launch_cmd, str):
            self.launch_cmd = shlex.split(launch_cmd)
        else:
            self.launch_cmd = [str(x) for x in launch_cmd]

        if autostart is None:
            self.autostart = os.environ.get("R550_AUTOSTART_STACK", "false").lower() in (
                "1",
                "true",
                "yes",
            )
        else:
            self.autostart = bool(autostart)

        if sim_mode is None:
            joined = " ".join(self.launch_cmd)
            self.sim_mode = (
                os.environ.get("R550_SIM_MODE", "false").lower() in ("1", "true", "yes")
                or "sim_stack" in joined
                or "r550_sim" in joined
            )
        else:
            self.sim_mode = bool(sim_mode)

        self.devices = tuple(devices) if devices is not None else DEFAULT_DEVICES
        self.proc_root = Path(proc_root)
        self.sys_class_net = Path(sys_class_net)
        self.user = user or _default_user()
        self._bag_cmd_builder = bag_cmd_builder

        self._lock = threading.Lock()
        self._stack_proc: subprocess.Popen[Any] | None = None
        self._stack_log_fh: Any = None
        self._bag_proc: subprocess.Popen[Any] | None = None
        self._bag_log_fh: Any = None
        self._bag_name: str | None = None

    def is_running(self) -> bool:
        with self._lock:
            return self._stack_proc is not None and self._stack_proc.poll() is None

    def is_recording(self) -> bool:
        with self._lock:
            return self._bag_proc is not None and self._bag_proc.poll() is None

    def preflight(self, require_devices: bool = False) -> dict[str, Any]:
        report = run_preflight(
            user=self.user,
            proc_root=self.proc_root,
            sys_class_net=self.sys_class_net,
            devices=self.devices,
            require_devices=require_devices,
        )
        return {
            **report,
            "sim_mode": self.sim_mode,
            "stack_running": self.is_running(),
            "recording": self.is_recording(),
            "build_info": read_build_info(self.ws_dir),
        }

    def status(self) -> dict[str, Any]:
        with self._lock:
            running = self._stack_proc is not None and self._stack_proc.poll() is None
            stack_pid = self._stack_proc.pid if running and self._stack_proc else None
            stack_exit = (
                self._stack_proc.returncode
                if self._stack_proc is not None and not running
                else None
            )
            recording = self._bag_proc is not None and self._bag_proc.poll() is None
            bag_name = self._bag_name if recording else None
        return {
            "running": running,
            "pid": stack_pid,
            "last_exit_code": stack_exit,
            "sim_mode": self.sim_mode,
            "autostart": self.autostart,
            "launch_cmd": list(self.launch_cmd),
            "recording": recording,
            "recording_name": bag_name,
            "build_info": read_build_info(self.ws_dir),
        }

    def start_stack(
        self,
        launch_cmd: Sequence[str] | str | None = None,
        *,
        skip_preflight: bool | None = None,
        enable_commands: bool = WEB_DEFAULT_ENABLE_COMMANDS,
    ) -> dict[str, Any]:
        if not isinstance(enable_commands, bool):
            return {
                "ok": False,
                "error": "invalid_payload",
                "message": "enable_commands must be a boolean",
            }
        with self._lock:
            if self._stack_proc is not None and self._stack_proc.poll() is None:
                return {
                    "ok": False,
                    "error": "stack_already_running",
                    "message": "ROS stack is already running.",
                    "pid": self._stack_proc.pid,
                }

            cmd = (
                shlex.split(launch_cmd)
                if isinstance(launch_cmd, str)
                else ([str(x) for x in launch_cmd] if launch_cmd is not None else list(self.launch_cmd))
            )
            # Why: CLI launch files default enable_commands:=false for safety; web-console
            # launches pass enable_commands:=true (unless explicitly overridden) only for
            # `ros2 launch` invocations so custom test commands are not altered.
            if (
                len(cmd) >= 2
                and Path(cmd[0]).name == "ros2"
                and cmd[1] == "launch"
                and not any(arg.startswith("enable_commands:=") for arg in cmd)
            ):
                cmd.append(f"enable_commands:={'true' if enable_commands else 'false'}")
            should_skip = self.sim_mode if skip_preflight is None else bool(skip_preflight)
            if not should_skip:
                dev_report = check_devices(self.proc_root, self.devices, require_devices=False)
                occupied = [item for item in dev_report["items"] if item["occupied_by"]]
                if occupied:
                    details = "; ".join(
                        f"{item['path']} held by {item['occupied_by']}" for item in occupied
                    )
                    return {
                        "ok": False,
                        "error": "device_occupied",
                        "message": f"Hardware device occupied: {details}",
                        "devices": dev_report,
                    }

            log_path = self.var_dir / "logs" / "stack.log"
            log_path.parent.mkdir(parents=True, exist_ok=True)
            log_fh = log_path.open("a", encoding="utf-8")

            child_env = os.environ.copy()
            child_env["R550_WS_DIR"] = str(self.ws_dir)
            child_env["R550_VAR_DIR"] = str(self.var_dir)
            overrides_path = self.var_dir / "config" / "overrides.yaml"
            if overrides_path.is_file():
                child_env["R550_OVERRIDES_FILE"] = str(overrides_path)

            try:
                proc = subprocess.Popen(
                    cmd,
                    cwd=str(self.var_dir),
                    env=child_env,
                    stdout=log_fh,
                    stderr=subprocess.STDOUT,
                    start_new_session=True,
                )
            except OSError as exc:
                log_fh.close()
                return {
                    "ok": False,
                    "error": "spawn_failed",
                    "message": str(exc),
                }

            self._stack_proc = proc
            self._stack_log_fh = log_fh
            LOGGER.info("Started ROS stack process group pid=%d cmd=%s", proc.pid, cmd)
            return {"ok": True, "pid": proc.pid, "cmd": cmd}

    def stop_stack(self, timeout_sec: float = 5.0) -> dict[str, Any]:
        with self._lock:
            proc = self._stack_proc
            log_fh = self._stack_log_fh
            self._stack_proc = None
            self._stack_log_fh = None

        if proc is None or proc.poll() is not None:
            if log_fh is not None:
                log_fh.close()
            return {"ok": True, "stopped": False, "message": "ROS stack was not running."}

        _terminate_process_group(proc, first_signal=signal.SIGTERM, timeout_sec=timeout_sec)
        if log_fh is not None:
            log_fh.close()
        LOGGER.info("Stopped ROS stack process group pid=%d", proc.pid)
        return {"ok": True, "stopped": True, "pid": proc.pid}

    def export_map(
        self,
        *,
        name: str | None = None,
        grid: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        """Export an OccupancyGrid snapshot (`width`, `height`, `resolution`, `origin_x`, `origin_y`, `data`) to `<var>/maps/`."""
        if grid is None:
            raise ValueError("No /map data available to export")
        width = int(grid["width"])
        height = int(grid["height"])
        resolution = float(grid["resolution"])
        origin_x = float(grid.get("origin_x", 0.0))
        origin_y = float(grid.get("origin_y", 0.0))
        data = list(grid["data"])
        if width <= 0 or height <= 0 or resolution <= 0.0 or len(data) != width * height:
            raise ValueError("Invalid map grid dimensions")

        maps_dir = self.var_dir / "maps"
        maps_dir.mkdir(parents=True, exist_ok=True)
        map_name = _sanitize_name(name, "map")
        pgm_path = maps_dir / f"{map_name}.pgm"
        yaml_path = maps_dir / f"{map_name}.yaml"

        # ROS map_server PGM convention: row 0 in file is top (max y = height - 1).
        pixels = bytearray(width * height)
        for y in range(height):
            src_row = (height - 1 - y) * width
            dst_row = y * width
            for x in range(width):
                val = int(data[src_row + x])
                if val < 0:
                    px = 205
                elif val >= 65:
                    px = 0
                else:
                    px = max(0, min(254, int(round(254.0 * (100.0 - val) / 100.0))))
                pixels[dst_row + x] = px

        header = f"P5\n{width} {height}\n255\n".encode("ascii")
        pgm_path.write_bytes(header + bytes(pixels))

        meta = {
            "image": pgm_path.name,
            "mode": "trinary",
            "resolution": resolution,
            "origin": [origin_x, origin_y, 0.0],
            "negate": 0,
            "occupied_thresh": 0.65,
            "free_thresh": 0.196,
        }
        yaml_path.write_text(yaml.safe_dump(meta, sort_keys=False), encoding="utf-8")
        return {
            "ok": True,
            "name": map_name,
            "pgm_path": str(pgm_path),
            "yaml_path": str(yaml_path),
        }

    def list_maps(self) -> list[dict[str, Any]]:
        maps_dir = self.var_dir / "maps"
        if not maps_dir.is_dir():
            return []
        items: list[dict[str, Any]] = []
        for yml in sorted(maps_dir.glob("*.yaml"), key=lambda p: p.stat().st_mtime, reverse=True):
            items.append(
                {
                    "name": yml.stem,
                    "yaml_path": str(yml),
                    "pgm_path": str(yml.with_suffix(".pgm")),
                    "mtime": yml.stat().st_mtime,
                }
            )
        return items

    def start_recording(
        self,
        *,
        name: str | None = None,
        topics: list[str] | None = None,
    ) -> dict[str, Any]:
        with self._lock:
            if self._bag_proc is not None and self._bag_proc.poll() is None:
                return {
                    "ok": False,
                    "error": "already_recording",
                    "name": self._bag_name,
                }

            bags_dir = self.var_dir / "bags"
            bags_dir.mkdir(parents=True, exist_ok=True)
            bag_name = _sanitize_name(name, "r550_bag")
            bag_path = bags_dir / bag_name

            if self._bag_cmd_builder is not None:
                cmd = self._bag_cmd_builder(bag_path, topics)
            else:
                cmd = ["ros2", "bag", "record", "-s", "mcap", "-o", str(bag_path)]
                if topics:
                    cmd.extend(topics)
                else:
                    cmd.append("-a")

            log_path = self.var_dir / "logs" / "bag_record.log"
            log_path.parent.mkdir(parents=True, exist_ok=True)
            log_fh = log_path.open("a", encoding="utf-8")
            try:
                proc = subprocess.Popen(
                    cmd,
                    cwd=str(self.var_dir),
                    stdout=log_fh,
                    stderr=subprocess.STDOUT,
                    start_new_session=True,
                )
            except OSError as exc:
                log_fh.close()
                return {"ok": False, "error": "spawn_failed", "message": str(exc)}

            self._bag_proc = proc
            self._bag_log_fh = log_fh
            self._bag_name = bag_name
            return {"ok": True, "name": bag_name, "path": str(bag_path), "pid": proc.pid}

    def stop_recording(self, timeout_sec: float = 5.0) -> dict[str, Any]:
        with self._lock:
            proc = self._bag_proc
            log_fh = self._bag_log_fh
            bag_name = self._bag_name
            self._bag_proc = None
            self._bag_log_fh = None
            self._bag_name = None

        if proc is None or proc.poll() is not None:
            if log_fh is not None:
                log_fh.close()
            return {"ok": True, "stopped": False, "name": bag_name}

        _terminate_process_group(proc, first_signal=signal.SIGINT, timeout_sec=timeout_sec)
        if log_fh is not None:
            log_fh.close()
        return {"ok": True, "stopped": True, "name": bag_name}

    def read_stack_log_tail(
        self,
        max_lines: int = DEFAULT_LOG_TAIL_LINES,
        max_bytes: int = DEFAULT_LOG_TAIL_BYTES,
    ) -> dict[str, Any]:
        """Safely read the tail of `<var_dir>/logs/stack.log` without raising on missing files."""
        safe_lines = (
            DEFAULT_LOG_TAIL_LINES
            if isinstance(max_lines, bool) or not isinstance(max_lines, int)
            else max(1, min(MAX_LOG_TAIL_LINES, max_lines))
        )
        safe_bytes = (
            DEFAULT_LOG_TAIL_BYTES
            if isinstance(max_bytes, bool) or not isinstance(max_bytes, int)
            else max(1, max_bytes)
        )
        log_path = self.var_dir / "logs" / "stack.log"
        empty = {
            "exists": False,
            "path": str(log_path),
            "lines": [],
            "text": "",
            "size_bytes": 0,
            "mtime": None,
        }
        try:
            st = log_path.stat()
            if not log_path.is_file():
                return empty
            size_bytes = int(st.st_size)
            mtime = float(st.st_mtime)
            start_pos = max(0, size_bytes - safe_bytes)
            with log_path.open("rb") as fh:
                if start_pos > 0:
                    fh.seek(start_pos)
                chunk = fh.read(safe_bytes)
        except OSError:
            return empty

        decoded = chunk.decode("utf-8", errors="replace")
        all_lines = decoded.splitlines()
        # Why: Seeking by byte offset can land mid-line or mid-UTF-8 sequence; drop the partial leading line.
        if start_pos > 0 and len(all_lines) > 1:
            all_lines = all_lines[1:]
        tail_lines = all_lines[-safe_lines:] if all_lines else []
        return {
            "exists": True,
            "path": str(log_path),
            "lines": tail_lines,
            "text": "\n".join(tail_lines),
            "size_bytes": size_bytes,
            "mtime": mtime,
        }

    def list_bags(self) -> list[dict[str, Any]]:
        bags_dir = self.var_dir / "bags"
        if not bags_dir.is_dir():
            return []
        items: list[dict[str, Any]] = []
        for entry in sorted(bags_dir.iterdir(), key=lambda p: p.stat().st_mtime, reverse=True):
            if entry.is_dir():
                items.append(
                    {
                        "name": entry.name,
                        "path": str(entry),
                        "mtime": entry.stat().st_mtime,
                    }
                )
        return items

    def close(self) -> None:
        self.stop_recording(timeout_sec=3.0)
        self.stop_stack(timeout_sec=3.0)
