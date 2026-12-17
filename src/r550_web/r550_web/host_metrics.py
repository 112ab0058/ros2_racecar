"""Pure-Python host resource & Ollama residency collector for R550 Telemetry Monitor."""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
import threading
import time
from typing import Any
import urllib.parse
import urllib.request

# Ref: docs/REFERENCE.md#ENV-CONFIG (default host metrics cache interval)
DEFAULT_HOST_METRICS_INTERVAL_SEC = 2.0

# Ref: docs/REFERENCE.md#ENV-CONFIG (network_mode: host uses loopback for Ollama sidecar)
DEFAULT_OLLAMA_URL = "http://127.0.0.1:11434"

# Ref: docs/REFERENCE.md#ENV-CONFIG (short HTTP timeout so offline Ollama never stalls monitor)
OLLAMA_PS_TIMEOUT_SEC = 0.8

PROC_STAT_PATH = Path("/proc/stat")
PROC_MEMINFO_PATH = Path("/proc/meminfo")
THERMAL_SYS_DIR = Path("/sys/class/thermal")


def parse_proc_meminfo(text: str) -> dict[str, Any]:
    """Parse Linux `/proc/meminfo` text into unified memory and swap MiB metrics."""
    kb: dict[str, int] = {}
    for line in text.splitlines():
        if ":" not in line:
            continue
        key, rest = line.split(":", 1)
        parts = rest.strip().split()
        if not parts:
            continue
        try:
            kb[key.strip()] = int(parts[0])
        except ValueError:
            continue

    total_kb = kb.get("MemTotal", 0)
    if "MemAvailable" in kb:
        avail_kb = kb["MemAvailable"]
    else:
        avail_kb = kb.get("MemFree", 0) + kb.get("Buffers", 0) + kb.get("Cached", 0)

    used_kb = max(0, total_kb - avail_kb) if total_kb > 0 else 0
    swap_total_kb = kb.get("SwapTotal", 0)
    swap_free_kb = kb.get("SwapFree", 0)
    swap_used_kb = max(0, swap_total_kb - swap_free_kb) if swap_total_kb > 0 else 0

    total_mb = round(total_kb / 1024.0, 1)
    avail_mb = round(avail_kb / 1024.0, 1)
    used_mb = round(used_kb / 1024.0, 1)
    used_pct = round((used_kb / total_kb) * 100.0, 1) if total_kb > 0 else 0.0

    swap_total_mb = round(swap_total_kb / 1024.0, 1)
    swap_used_mb = round(swap_used_kb / 1024.0, 1)
    swap_pct = round((swap_used_kb / swap_total_kb) * 100.0, 1) if swap_total_kb > 0 else 0.0

    return {
        "total_mb": total_mb,
        "used_mb": used_mb,
        "available_mb": avail_mb,
        "used_pct": used_pct,
        "swap_total_mb": swap_total_mb,
        "swap_used_mb": swap_used_mb,
        "swap_pct": swap_pct,
    }


def parse_proc_stat_cpu_line(text: str) -> tuple[int, int] | None:
    """Parse aggregate `cpu` line from `/proc/stat` into `(idle_ticks, total_ticks)`."""
    for line in text.splitlines():
        if not line.startswith("cpu "):
            continue
        parts = line.split()
        if len(parts) < 5:
            return None
        try:
            values = [int(v) for v in parts[1:]]
        except ValueError:
            return None
        idle = values[3] + (values[4] if len(values) > 4 else 0)
        total = sum(values)
        return idle, total
    return None


def compute_cpu_percent(
    prev: tuple[int, int] | None,
    curr: tuple[int, int] | None,
) -> float | None:
    """Compute CPU utilization percentage between two `(idle, total)` `/proc/stat` samples."""
    if prev is None or curr is None:
        return None
    idle_delta = curr[0] - prev[0]
    total_delta = curr[1] - prev[1]
    if total_delta <= 0:
        return None
    busy_pct = (1.0 - (idle_delta / total_delta)) * 100.0
    if not math.isfinite(busy_pct):
        return None
    return round(max(0.0, min(100.0, busy_pct)), 1)


def read_thermal_zones(thermal_dir: Path = THERMAL_SYS_DIR) -> list[dict[str, Any]]:
    """Read Linux `/sys/class/thermal/thermal_zone*` temperatures in Celsius."""
    if not thermal_dir.is_dir():
        return []
    zones: list[dict[str, Any]] = []
    try:
        entries = sorted(thermal_dir.glob("thermal_zone*"))
    except OSError:
        return []

    for entry in entries:
        temp_file = entry / "temp"
        type_file = entry / "type"
        try:
            raw_temp = temp_file.read_text(encoding="utf-8").strip()
            milli_c = int(raw_temp)
            zone_type = (
                type_file.read_text(encoding="utf-8").strip()
                if type_file.is_file()
                else entry.name
            )
        except (OSError, ValueError):
            continue
        temp_c = milli_c / 1000.0 if abs(milli_c) > 200 else float(milli_c)
        if not math.isfinite(temp_c):
            continue
        zones.append(
            {
                "zone": entry.name,
                "type": zone_type or entry.name,
                "temp_c": round(temp_c, 1),
            }
        )
    return zones


def parse_ollama_ps_payload(payload: dict[str, Any]) -> dict[str, Any]:
    """Parse Ollama `/api/ps` JSON response into a compact model residency summary."""
    raw_models = payload.get("models", [])
    if not isinstance(raw_models, list):
        raw_models = []

    models: list[dict[str, Any]] = []
    total_size_bytes = 0
    total_vram_bytes = 0

    for item in raw_models:
        if not isinstance(item, dict):
            continue
        name = str(item.get("name") or item.get("model") or "unknown")
        size_b = item.get("size", 0)
        vram_b = item.get("size_vram", 0)
        size_bytes = int(size_b) if isinstance(size_b, (int, float)) and not isinstance(size_b, bool) else 0
        vram_bytes = int(vram_b) if isinstance(vram_b, (int, float)) and not isinstance(vram_b, bool) else 0
        total_size_bytes += max(0, size_bytes)
        total_vram_bytes += max(0, vram_bytes)
        models.append(
            {
                "name": name,
                "size_mb": round(max(0, size_bytes) / (1024.0 * 1024.0), 1),
                "vram_mb": round(max(0, vram_bytes) / (1024.0 * 1024.0), 1),
                "expires_at": str(item.get("expires_at", "")),
            }
        )

    return {
        "reachable": True,
        "models": models,
        "model_count": len(models),
        "total_size_mb": round(total_size_bytes / (1024.0 * 1024.0), 1),
        "total_vram_mb": round(total_vram_bytes / (1024.0 * 1024.0), 1),
    }


def fetch_ollama_ps(
    ollama_url: str,
    *,
    timeout_sec: float = OLLAMA_PS_TIMEOUT_SEC,
) -> dict[str, Any]:
    """Query Ollama `/api/ps` with a short timeout, returning graceful offline status on failure."""
    base = ollama_url.strip().rstrip("/")
    if not base:
        return {"reachable": False, "models": [], "model_count": 0, "error": "unconfigured"}
    url = f"{base}/api/ps"
    try:
        req = urllib.request.Request(url, method="GET")
        with urllib.request.urlopen(req, timeout=timeout_sec) as resp:
            raw = resp.read().decode("utf-8", errors="replace")
        parsed = json.loads(raw)
        if not isinstance(parsed, dict):
            return {"reachable": False, "models": [], "model_count": 0, "error": "invalid_json"}
        return parse_ollama_ps_payload(parsed)
    except Exception as exc:
        return {
            "reachable": False,
            "models": [],
            "model_count": 0,
            "total_size_mb": 0.0,
            "total_vram_mb": 0.0,
            "error": str(exc),
        }


def _normalize_ollama_url(raw: str) -> str:
    """Normalize host:port or 0.0.0.0:port Ollama URLs to an http:// client endpoint."""
    cleaned = raw.strip().rstrip("/")
    if not cleaned:
        return ""
    if "://" not in cleaned:
        cleaned = f"http://{cleaned}"
    parts = urllib.parse.urlsplit(cleaned)
    if parts.hostname == "0.0.0.0":
        # Why: OLLAMA_HOST often uses 0.0.0.0:PORT to bind all interfaces;
        # normalize to loopback so client HTTP probes connect reliably.
        netloc = f"127.0.0.1:{parts.port}" if parts.port is not None else "127.0.0.1"
        return urllib.parse.urlunsplit(
            (parts.scheme, netloc, parts.path, parts.query, parts.fragment)
        ).rstrip("/")
    return cleaned


def _resolve_ollama_url(explicit_url: str | None) -> str:
    """Resolve Ollama base URL from explicit arg or R550_OLLAMA_URL / OLLAMA_BASE_URL / OLLAMA_HOST."""
    if explicit_url is not None:
        return _normalize_ollama_url(str(explicit_url))
    for env_key in ("R550_OLLAMA_URL", "OLLAMA_BASE_URL", "OLLAMA_HOST"):
        env_val = os.environ.get(env_key, "").strip()
        if env_val:
            return _normalize_ollama_url(env_val)
    return DEFAULT_OLLAMA_URL


class HostMetricsCollector:
    """Thread-safe host CPU, memory, swap, thermal, and Ollama residency collector."""

    def __init__(
        self,
        *,
        proc_stat_path: Path = PROC_STAT_PATH,
        proc_meminfo_path: Path = PROC_MEMINFO_PATH,
        thermal_dir: Path = THERMAL_SYS_DIR,
        ollama_url: str | None = None,
        min_interval_sec: float = DEFAULT_HOST_METRICS_INTERVAL_SEC,
        ollama_fetcher: Any = None,
    ) -> None:
        self._proc_stat_path = proc_stat_path
        self._proc_meminfo_path = proc_meminfo_path
        self._thermal_dir = thermal_dir
        self._ollama_url = _resolve_ollama_url(ollama_url)
        self._min_interval_sec = max(0.1, float(min_interval_sec))
        self._ollama_fetcher = ollama_fetcher or fetch_ollama_ps

        self._lock = threading.Lock()
        self._prev_cpu: tuple[int, int] | None = None
        self._last_collected_at: float = 0.0
        self._cached: dict[str, Any] | None = None

    def collect(self, *, force: bool = False) -> dict[str, Any]:
        """Return cached or freshly sampled host metrics without blocking on missing Linux procfs."""
        now = time.monotonic()
        with self._lock:
            if (
                not force
                and self._cached is not None
                and (now - self._last_collected_at) < self._min_interval_sec
            ):
                return dict(self._cached)
            prev_cpu = self._prev_cpu

        cpu_pct: float | None = None
        curr_cpu: tuple[int, int] | None = None
        try:
            stat_text = self._proc_stat_path.read_text(encoding="utf-8")
            curr_cpu = parse_proc_stat_cpu_line(stat_text)
            cpu_pct = compute_cpu_percent(prev_cpu, curr_cpu)
        except OSError:
            curr_cpu = None

        memory: dict[str, Any] = {
            "total_mb": 0.0,
            "used_mb": 0.0,
            "available_mb": 0.0,
            "used_pct": 0.0,
            "swap_total_mb": 0.0,
            "swap_used_mb": 0.0,
            "swap_pct": 0.0,
        }
        try:
            mem_text = self._proc_meminfo_path.read_text(encoding="utf-8")
            memory = parse_proc_meminfo(mem_text)
        except OSError:
            pass

        thermals = read_thermal_zones(self._thermal_dir)
        ollama = self._ollama_fetcher(self._ollama_url)

        snapshot: dict[str, Any] = {
            "cpu_pct": cpu_pct,
            "memory": memory,
            "thermals": thermals,
            "ollama": ollama,
            "collected_at": time.time(),
        }

        with self._lock:
            if curr_cpu is not None:
                self._prev_cpu = curr_cpu
            self._last_collected_at = time.monotonic()
            self._cached = snapshot
            return dict(snapshot)
