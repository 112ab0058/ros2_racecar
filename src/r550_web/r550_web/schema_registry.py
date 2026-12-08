"""Declarative settings_schema.yaml discovery, ROS 2 Parameter Service bridge, and overrides persistence."""

from __future__ import annotations

from collections.abc import Iterable, Sequence
import logging
import os
from pathlib import Path
import threading
from typing import Any

from ament_index_python.packages import get_package_share_directory
from ament_index_python.resources import get_resource, get_resources
from rcl_interfaces.msg import Parameter as RosParameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
import rclpy
from rclpy.node import Node
import yaml

LOGGER = logging.getLogger(__name__)

SCHEMA_RESOURCE_TYPE = "r550_settings_schema"


def _normalize_schema(raw: Any, source_path: Path, package_name: str) -> dict[str, Any] | None:
    if not isinstance(raw, dict):
        return None
    group_id = str(raw.get("group_id", "")).strip()
    title = str(raw.get("title", "")).strip() or group_id
    node = str(raw.get("node", "")).strip()
    fields = raw.get("fields", [])
    if not group_id or not node or not isinstance(fields, list):
        return None
    if not node.startswith("/"):
        node = "/" + node

    normalized_fields: list[dict[str, Any]] = []
    for item in fields:
        if not isinstance(item, dict):
            continue
        name = str(item.get("name", "")).strip()
        if not name:
            continue
        field: dict[str, Any] = {
            "name": name,
            "label": str(item.get("label", name)),
            "type": str(item.get("type", "text")),
        }
        for key in ("min", "max", "step", "options", "description", "default"):
            if key in item and item[key] is not None:
                field[key] = item[key]
        normalized_fields.append(field)

    return {
        "group_id": group_id,
        "title": title,
        "node": node,
        "package": package_name,
        "preview_image_topic": str(raw.get("preview_image_topic", "") or "").strip(),
        "source_path": str(source_path),
        "fields": normalized_fields,
    }


def _discover_from_ament_index() -> list[tuple[str, Path]]:
    found: list[tuple[str, Path]] = []
    try:
        schema_pkgs = get_resources(SCHEMA_RESOURCE_TYPE)
    except Exception:
        schema_pkgs = {}

    for pkg in sorted(schema_pkgs):
        try:
            content, _prefix = get_resource(SCHEMA_RESOURCE_TYPE, pkg)
            share_dir = Path(get_package_share_directory(pkg))
            rel = content.strip()
            candidates = []
            if rel:
                candidates.append(share_dir / rel)
            candidates.extend([share_dir / "settings_schema.yaml", share_dir / "config" / "settings_schema.yaml"])
            for cand in candidates:
                if cand.is_file():
                    found.append((pkg, cand))
                    break
        except Exception as exc:
            LOGGER.debug("Skipping ament schema resource %s: %s", pkg, exc)

    try:
        all_pkgs = get_resources("packages")
    except Exception:
        all_pkgs = {}

    for pkg in sorted(all_pkgs):
        if not pkg.startswith("r550_"):
            continue
        try:
            share_dir = Path(get_package_share_directory(pkg))
        except Exception:
            continue
        for cand in (share_dir / "settings_schema.yaml", share_dir / "config" / "settings_schema.yaml"):
            if cand.is_file():
                found.append((pkg, cand))
                break

    return found


def _discover_from_dir(root: Path) -> list[tuple[str, Path]]:
    found: list[tuple[str, Path]] = []
    if not root.is_dir():
        return found

    direct = root / "settings_schema.yaml"
    if direct.is_file():
        found.append((root.name, direct))

    res_dir = root / "share" / "ament_index" / "resource_index" / SCHEMA_RESOURCE_TYPE
    if res_dir.is_dir():
        for entry in sorted(res_dir.iterdir()):
            if not entry.is_file():
                continue
            rel = entry.read_text(encoding="utf-8").strip()
            share_pkg = root / "share" / entry.name
            for cand in (
                share_pkg / rel if rel else share_pkg / "settings_schema.yaml",
                share_pkg / "config" / "settings_schema.yaml",
                share_pkg / "settings_schema.yaml",
            ):
                if cand.is_file():
                    found.append((entry.name, cand))
                    break

    for child in sorted(root.iterdir()):
        if not child.is_dir():
            continue
        for cand in (child / "settings_schema.yaml", child / "config" / "settings_schema.yaml"):
            if cand.is_file():
                found.append((child.name, cand))
                break

    return found


def discover_schemas(
    extra_dirs: Sequence[str | Path] | None = None,
    *,
    use_ament_index: bool = True,
) -> list[dict[str, Any]]:
    """Discover all `settings_schema.yaml` manifests from ament_index and extra paths."""
    candidates: list[tuple[str, Path]] = []
    if use_ament_index:
        candidates.extend(_discover_from_ament_index())

    dirs: list[Path] = []
    env_extra = os.environ.get("R550_EXTRA_SCHEMA_DIRS", "").strip()
    if env_extra:
        for item in env_extra.split(os.pathsep):
            if item.strip():
                dirs.append(Path(item.strip()))
    if extra_dirs:
        dirs.extend(Path(d) for d in extra_dirs)

    for directory in dirs:
        candidates.extend(_discover_from_dir(directory))

    seen_keys: set[tuple[str, str]] = set()
    seen_paths: set[str] = set()
    schemas: list[dict[str, Any]] = []
    for pkg, path in candidates:
        real = str(path.resolve())
        if real in seen_paths:
            continue
        try:
            raw = yaml.safe_load(path.read_text(encoding="utf-8"))
        except (OSError, yaml.YAMLError) as exc:
            LOGGER.warning("Failed to parse schema %s: %s", path, exc)
            continue
        norm = _normalize_schema(raw, path, pkg)
        if norm is None:
            continue
        key = (norm["group_id"], norm["node"])
        if key in seen_keys:
            continue
        seen_paths.add(real)
        seen_keys.add(key)
        schemas.append(norm)
    return schemas


def decode_parameter_value(val: ParameterValue) -> Any:
    """Convert `rcl_interfaces/msg/ParameterValue` into a JSON-serializable Python value."""
    ptype = val.type
    if ptype == ParameterType.PARAMETER_BOOL:
        return bool(val.bool_value)
    if ptype == ParameterType.PARAMETER_INTEGER:
        return int(val.integer_value)
    if ptype == ParameterType.PARAMETER_DOUBLE:
        return float(val.double_value)
    if ptype == ParameterType.PARAMETER_STRING:
        return str(val.string_value)
    if ptype == ParameterType.PARAMETER_BYTE_ARRAY:
        return list(val.byte_array_value)
    if ptype == ParameterType.PARAMETER_BOOL_ARRAY:
        return list(val.bool_array_value)
    if ptype == ParameterType.PARAMETER_INTEGER_ARRAY:
        return list(val.integer_array_value)
    if ptype == ParameterType.PARAMETER_DOUBLE_ARRAY:
        return list(val.double_array_value)
    if ptype == ParameterType.PARAMETER_STRING_ARRAY:
        return list(val.string_array_value)
    return None


def encode_parameter_value(value: Any, *, field_meta: dict[str, Any] | None = None, current_type: int | None = None) -> ParameterValue:
    """Encode Python value into `rcl_interfaces/msg/ParameterValue`."""
    pv = ParameterValue()

    if isinstance(value, bool) or current_type == ParameterType.PARAMETER_BOOL or (field_meta and field_meta.get("type") == "boolean"):
        pv.type = ParameterType.PARAMETER_BOOL
        if isinstance(value, str):
            pv.bool_value = value.strip().lower() in ("1", "true", "yes", "on")
        else:
            pv.bool_value = bool(value)
        return pv

    if current_type == ParameterType.PARAMETER_INTEGER:
        pv.type = ParameterType.PARAMETER_INTEGER
        pv.integer_value = int(round(float(value)))
        return pv

    if current_type == ParameterType.PARAMETER_DOUBLE:
        pv.type = ParameterType.PARAMETER_DOUBLE
        pv.double_value = float(value)
        return pv

    if current_type == ParameterType.PARAMETER_STRING:
        pv.type = ParameterType.PARAMETER_STRING
        pv.string_value = str(value)
        return pv

    if isinstance(value, int):
        if field_meta and any(isinstance(field_meta.get(k), float) for k in ("min", "max", "step")):
            pv.type = ParameterType.PARAMETER_DOUBLE
            pv.double_value = float(value)
        else:
            pv.type = ParameterType.PARAMETER_INTEGER
            pv.integer_value = int(value)
        return pv

    if isinstance(value, float):
        pv.type = ParameterType.PARAMETER_DOUBLE
        pv.double_value = float(value)
        return pv

    if isinstance(value, str):
        if field_meta and field_meta.get("type") in ("number", "slider"):
            num = float(value)
            if num.is_integer() and not any(isinstance(field_meta.get(k), float) for k in ("min", "max", "step")):
                pv.type = ParameterType.PARAMETER_INTEGER
                pv.integer_value = int(num)
            else:
                pv.type = ParameterType.PARAMETER_DOUBLE
                pv.double_value = num
            return pv
        pv.type = ParameterType.PARAMETER_STRING
        pv.string_value = value
        return pv

    raise TypeError(f"Unsupported parameter value type: {type(value).__name__}")


class OverridesStore:
    """Reads and writes persistent parameter overrides in `<var>/config/overrides.yaml`."""

    def __init__(self, var_dir: str | Path) -> None:
        self.var_dir = Path(var_dir)
        self.path = self.var_dir / "config" / "overrides.yaml"
        self._lock = threading.Lock()

    def _read_raw(self) -> dict[str, Any]:
        if not self.path.is_file():
            return {}
        try:
            data = yaml.safe_load(self.path.read_text(encoding="utf-8"))
        except (OSError, yaml.YAMLError):
            return {}
        return data if isinstance(data, dict) else {}

    def _write_raw(self, data: dict[str, Any]) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.path.with_suffix(".yaml.tmp")
        tmp.write_text(yaml.safe_dump(data, sort_keys=True, allow_unicode=True), encoding="utf-8")
        os.replace(tmp, self.path)

    def load(self) -> dict[str, dict[str, Any]]:
        """Return `{node_name: {param_name: value}}` from `overrides.yaml`."""
        with self._lock:
            raw = self._read_raw()
        out: dict[str, dict[str, Any]] = {}
        for node_name, block in raw.items():
            if not isinstance(block, dict):
                continue
            params = block.get("ros__parameters", block)
            if isinstance(params, dict) and params:
                out[str(node_name)] = dict(params)
        return out

    def save_node_params(self, node_name: str, params: dict[str, Any]) -> Path:
        """Persist `params` for `node_name` in ROS 2 `ros__parameters` YAML structure."""
        key = node_name if node_name.startswith("/") else "/" + node_name
        with self._lock:
            raw = self._read_raw()
            existing_block = raw.get(key, {})
            if isinstance(existing_block, dict) and isinstance(existing_block.get("ros__parameters"), dict):
                merged = dict(existing_block["ros__parameters"])
            elif isinstance(existing_block, dict):
                merged = dict(existing_block)
            else:
                merged = {}
            merged.update(params)
            raw[key] = {"ros__parameters": merged}
            self._write_raw(raw)
        return self.path

    def reset_node(self, node_name: str) -> bool:
        """Remove saved overrides for `node_name`."""
        key = node_name if node_name.startswith("/") else "/" + node_name
        with self._lock:
            raw = self._read_raw()
            removed = False
            for candidate in (key, key.lstrip("/")):
                if candidate in raw:
                    raw.pop(candidate)
                    removed = True
            if removed:
                self._write_raw(raw)
        return removed

    def reset_all(self) -> None:
        """Clear all saved overrides."""
        with self._lock:
            self._write_raw({})


def _call_service_sync(node: Node, srv_type: Any, srv_name: str, req: Any, timeout_sec: float) -> Any:
    client = node.create_client(srv_type, srv_name)
    try:
        if not client.wait_for_service(timeout_sec=timeout_sec):
            raise TimeoutError(f"Service {srv_name} unavailable")
        future = client.call_async(req)
        deadline = node.get_clock().now().nanoseconds + int(timeout_sec * 1e9)
        while not future.done():
            if node.get_clock().now().nanoseconds >= deadline:
                raise TimeoutError(f"Service {srv_name} timed out")
            import time
            time.sleep(0.01)
        return future.result()
    finally:
        node.destroy_client(client)


class SchemaRegistry:
    """Discovers parameter schemas, queries/updates live ROS nodes, and manages overrides."""

    def __init__(
        self,
        *,
        var_dir: str | Path,
        extra_dirs: Sequence[str | Path] | None = None,
        use_ament_index: bool = True,
    ) -> None:
        self.var_dir = Path(var_dir)
        self.extra_dirs = list(extra_dirs) if extra_dirs else []
        self.use_ament_index = use_ament_index
        self.overrides = OverridesStore(self.var_dir)

    def discover(self) -> list[dict[str, Any]]:
        return discover_schemas(self.extra_dirs, use_ament_index=self.use_ament_index)

    def _get_raw_types(
        self,
        node: Node,
        target_node: str,
        names: Sequence[str],
        timeout_sec: float,
    ) -> dict[str, int]:
        srv_name = f"{target_node.rstrip('/')}/get_parameters"
        req = GetParameters.Request(names=list(names))
        resp = _call_service_sync(node, GetParameters, srv_name, req, timeout_sec)
        return {name: int(val.type) for name, val in zip(names, resp.values)}

    def get_parameters(
        self,
        node: Node,
        target_node: str,
        names: Sequence[str],
        *,
        timeout_sec: float = 1.5,
    ) -> dict[str, Any]:
        srv_name = f"{target_node.rstrip('/')}/get_parameters"
        req = GetParameters.Request(names=list(names))
        resp = _call_service_sync(node, GetParameters, srv_name, req, timeout_sec)
        return {
            name: decode_parameter_value(val)
            for name, val in zip(names, resp.values)
            if val.type != ParameterType.PARAMETER_NOT_SET
        }

    def apply_parameters(
        self,
        node: Node,
        target_node: str,
        updates: dict[str, Any],
        *,
        timeout_sec: float = 1.5,
        schema_fields: Iterable[dict[str, Any]] | None = None,
    ) -> dict[str, Any]:
        field_map = {f["name"]: f for f in (schema_fields or ()) if isinstance(f, dict) and "name" in f}
        try:
            live_types = self._get_raw_types(node, target_node, list(updates.keys()), timeout_sec)
        except Exception:
            live_types = {}

        params_msg: list[RosParameter] = []
        for name, val in updates.items():
            cur_type = live_types.get(name)
            if cur_type == ParameterType.PARAMETER_NOT_SET:
                cur_type = None
            pv = encode_parameter_value(val, field_meta=field_map.get(name), current_type=cur_type)
            params_msg.append(RosParameter(name=name, value=pv))

        srv_name = f"{target_node.rstrip('/')}/set_parameters"
        req = SetParameters.Request(parameters=params_msg)
        resp = _call_service_sync(node, SetParameters, srv_name, req, timeout_sec)
        results = [
            {"name": name, "successful": bool(r.successful), "reason": str(r.reason)}
            for name, r in zip(updates.keys(), resp.results)
        ]
        all_ok = all(r["successful"] for r in results)
        return {"ok": all_ok, "results": results}

    def enriched_schemas(self, node: Node | None = None, *, timeout_sec: float = 0.8) -> list[dict[str, Any]]:
        schemas = self.discover()
        saved = self.overrides.load()
        online_nodes: set[str] | None = None
        if node is not None:
            try:
                online_nodes = {
                    f"{ns.rstrip('/')}/{name}" if ns and ns != "/" else f"/{name}"
                    for name, ns in node.get_node_names_and_namespaces()
                }
            except Exception:
                online_nodes = None
        for group in schemas:
            target = group["node"]
            field_names = [f["name"] for f in group["fields"]]
            node_saved = saved.get(target, {})
            live_vals: dict[str, Any] = {}
            node_online = False
            is_reachable = online_nodes is None or target in online_nodes
            if node is not None and field_names and is_reachable:
                try:
                    live_vals = self.get_parameters(node, target, field_names, timeout_sec=timeout_sec)
                    node_online = True
                except Exception:
                    live_vals = {}
            group["node_online"] = node_online
            for field in group["fields"]:
                fname = field["name"]
                if fname in live_vals:
                    field["value"] = live_vals[fname]
                elif fname in node_saved:
                    field["value"] = node_saved[fname]
                if fname in node_saved:
                    field["override"] = node_saved[fname]
        return schemas
