#!/usr/bin/env python3
"""Host and hardware preflight checks for R550 runtime coexistence.

Checks:
1. loginctl Linger=yes (prevents logind RemoveIPC from wiping FastDDS /dev/shm).
2. Wi-Fi power_save status via `iw` (warns/fails if power_save is on).
3. Device fd occupation via /proc/<pid>/fd/* without opening target devices.
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import pwd
import re
import shutil
import subprocess
import sys
from typing import Any

# Ref: docs/REFERENCE.md#HW-USB (fixed by-id 0002 C30D, 0001 N10P, /dev/video0 C70)
DEFAULT_DEVICES = (
    "/dev/serial/by-id/usb-WCH.CN_USB_Single_Serial_0002-if00",
    "/dev/serial/by-id/usb-WCH.CN_USB_Single_Serial_0001-if00",
    "/dev/video0",
)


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
    # Ref: docs/PHYSICAL_DEFECTS.md#PHY-07 (prevent RemoveIPC from wiping /dev/shm)
    exe = shutil.which("loginctl")
    if not exe:
        return {"ok": False, "status": "unavailable", "user": user, "detail": "loginctl not found"}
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
    # Ref: docs/PHYSICAL_DEFECTS.md#PHY-10 (Wi-Fi power_save causes >0.35 s teleop jitter)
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
        m = re.search(r"Power save:\s*(\S+)", text, re.IGNORECASE)
        state = m.group(1).lower() if m else f"unknown ({text})"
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


def check_devices(proc_root: Path, devices: list[str], require_devices: bool) -> dict[str, Any]:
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
    user: str,
    proc_root: Path,
    sys_class_net: Path,
    devices: list[str],
    require_devices: bool,
) -> dict[str, Any]:
    """Execute all preflight checks and return a structured report."""
    linger = check_linger(user)
    wifi = check_wifi_power_save(sys_class_net)
    dev_report = check_devices(proc_root, devices, require_devices=require_devices)
    overall_ok = bool(linger["ok"] and wifi["ok"] and dev_report["ok"])
    return {
        "ok": overall_ok,
        "linger": linger,
        "wifi_power_save": wifi,
        "devices": dev_report,
    }


def _format_text(report: dict[str, Any]) -> str:
    lines = [
        f"Preflight overall: {'PASS' if report['ok'] else 'FAIL'}",
        f"- logind Linger ({report['linger']['user']}): {report['linger']['status']} "
        f"[{'OK' if report['linger']['ok'] else 'FAIL'}]",
        f"- Wi-Fi power_save: {report['wifi_power_save']['status']} "
        f"{report['wifi_power_save']['interfaces']} [{'OK' if report['wifi_power_save']['ok'] else 'FAIL'}]",
        f"- Hardware devices: [{'OK' if report['devices']['ok'] else 'FAIL'}]",
    ]
    for item in report["devices"]["items"]:
        status = "FREE" if not item["occupied_by"] else f"OCCUPIED by {item['occupied_by']}"
        lines.append(f"  * {item['path']} (exists={item['exists']}): {status}")
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json", action="store_true", help="Print structured JSON report")
    parser.add_argument("--user", default=_default_user(), help="Target user for loginctl Linger check")
    parser.add_argument("--proc-root", type=Path, default=Path("/proc"), help="Procfs root directory")
    parser.add_argument(
        "--sys-class-net",
        type=Path,
        default=Path("/sys/class/net"),
        help="Sysfs network class directory",
    )
    parser.add_argument(
        "--device",
        action="append",
        dest="devices",
        help="Target device path to check for open fd collisions (repeatable)",
    )
    parser.add_argument(
        "--require-devices",
        action="store_true",
        help="Fail if a target device path does not currently exist",
    )
    args = parser.parse_args(argv)

    devices = args.devices if args.devices else list(DEFAULT_DEVICES)
    report = run_preflight(
        user=args.user,
        proc_root=args.proc_root,
        sys_class_net=args.sys_class_net,
        devices=devices,
        require_devices=args.require_devices,
    )
    if args.json:
        print(json.dumps(report, indent=2))
    else:
        print(_format_text(report))
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
