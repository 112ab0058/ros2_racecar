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


def _normalize_node_name(raw_name: Any) -> str:
    name = str(raw_name or "").strip()
    if not name:
        return ""
    return name if name.startswith("/") else "/" + name


def _normalize_node_list(raw_list: Any, *, exclude: str) -> list[str]:
    if isinstance(raw_list, str):
        items: Sequence[Any] = [raw_list]
    elif isinstance(raw_list, Sequence) and not isinstance(raw_list, (bytes, bytearray)):
        items = raw_list
    else:
        return []
    out: list[str] = []
    for item in items:
        norm = _normalize_node_name(item)
        if norm and norm != exclude and norm not in out:
            out.append(norm)
    return out


def _normalize_group(raw: Any, source_path: Path, package_name: str) -> dict[str, Any] | None:
    if not isinstance(raw, dict):
        return None
    group_id = str(raw.get("group_id", "")).strip()
    title = str(raw.get("title", "")).strip() or group_id
    node = _normalize_node_name(raw.get("node", ""))
    fields = raw.get("fields", [])
    if not group_id or not node or not isinstance(fields, list):
        return None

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

    fallback_raw: list[Any] = []
    if isinstance(raw.get("fallback_nodes"), Sequence) and not isinstance(
        raw.get("fallback_nodes"), (str, bytes, bytearray)
    ):
        fallback_raw.extend(raw["fallback_nodes"])
    if raw.get("sim_node"):
        fallback_raw.append(raw["sim_node"])

    return {
        "group_id": group_id,
        "title": title,
        "node": node,
        "canonical_node": node,
        "sync_nodes": _normalize_node_list(raw.get("sync_nodes"), exclude=node),
        "fallback_nodes": _normalize_node_list(fallback_raw, exclude=node),
        "package": package_name,
        "preview_image_topic": str(raw.get("preview_image_topic", "") or "").strip(),
        "source_path": str(source_path),
        "fields": normalized_fields,
    }


def _normalize_schema(raw: Any, source_path: Path, package_name: str) -> list[dict[str, Any]]:
    if not isinstance(raw, dict):
        return []
    if isinstance(raw.get("groups"), list):
        out: list[dict[str, Any]] = []
        for item in raw["groups"]:
            norm = _normalize_group(item, source_path, package_name)
            if norm is not None:
                out.append(norm)
        return out
    single = _normalize_group(raw, source_path, package_name)
    return [single] if single is not None else []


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
        norms = _normalize_schema(raw, path, pkg)
        if not norms:
            continue
        seen_paths.add(real)
        for norm in norms:
            key = (norm["group_id"], norm["node"])
            if key in seen_keys:
                continue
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
        self._defaults_lock = threading.Lock()
        self._factory_defaults: dict[str, dict[str, Any]] = {}

    def discover(self) -> list[dict[str, Any]]:
        return discover_schemas(self.extra_dirs, use_ament_index=self.use_ament_index)

    @staticmethod
    def _online_nodes(node: Node | None) -> set[str] | None:
        if node is None:
            return None
        try:
            return {
                f"{ns.rstrip('/')}/{name}" if ns and ns != "/" else f"/{name}"
                for name, ns in node.get_node_names_and_namespaces()
            }
        except Exception:
            return None

    @staticmethod
    def _resolve_target_node(
        group: dict[str, Any], online_nodes: set[str] | None
    ) -> str:
        candidates = [group["canonical_node"], *group.get("fallback_nodes", [])]
        if online_nodes is not None:
            for cand in candidates:
                if cand in online_nodes:
                    return cand
        return group["node"]

    def resolve_group(
        self, target_node: str, node: Node | None = None
    ) -> tuple[dict[str, Any] | None, str, list[str]]:
        norm_target = _normalize_node_name(target_node)
        schemas = self.discover()
        group = next(
            (
                g
                for g in schemas
                if norm_target in (g["node"], g["canonical_node"], *g.get("fallback_nodes", []))
            ),
            None,
        )
        if group is None:
            return None, norm_target, []
        online_nodes = self._online_nodes(node)
        if online_nodes is not None and norm_target in online_nodes:
            active_target = norm_target
        else:
            active_target = self._resolve_target_node(group, online_nodes)
        return group, active_target, list(group.get("sync_nodes", []))

    def _record_factory_defaults(
        self,
        target_node: str,
        live_vals: dict[str, Any],
        saved_override_keys: Iterable[str] = (),
    ) -> None:
        if not live_vals:
            return
        saved_set = set(saved_override_keys)
        with self._defaults_lock:
            bucket = self._factory_defaults.setdefault(target_node, {})
            for name, val in live_vals.items():
                if name not in bucket and name not in saved_set:
                    bucket[name] = val

    def _capture_factory_defaults_from_node(
        self,
        node: Node,
        target_node: str,
        names: Sequence[str],
        *,
        timeout_sec: float,
    ) -> None:
        if not names:
            return
        saved = self.overrides.load().get(target_node, {})
        with self._defaults_lock:
            existing = self._factory_defaults.get(target_node, {})
            missing = [n for n in names if n not in existing and n not in saved]
        if not missing:
            return
        try:
            live = self.get_parameters(node, target_node, missing, timeout_sec=timeout_sec)
        except Exception:
            return
        self._record_factory_defaults(target_node, live, saved.keys())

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
        capture_defaults: bool = True,
    ) -> dict[str, Any]:
        field_map = {f["name"]: f for f in (schema_fields or ()) if isinstance(f, dict) and "name" in f}
        if capture_defaults:
            self._capture_factory_defaults_from_node(
                node, target_node, list(updates.keys()), timeout_sec=min(timeout_sec, 0.8)
            )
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

    def apply_group_parameters(
        self,
        node: Node,
        target_node: str,
        updates: dict[str, Any],
        *,
        timeout_sec: float = 1.5,
    ) -> dict[str, Any]:
        group, active_target, sync_nodes = self.resolve_group(target_node, node)
        fields = group["fields"] if group is not None else None
        primary = self.apply_parameters(
            node, active_target, updates, timeout_sec=timeout_sec, schema_fields=fields
        )
        synced: dict[str, Any] = {}
        for sn in sync_nodes:
            try:
                synced[sn] = self.apply_parameters(
                    node, sn, updates, timeout_sec=timeout_sec, schema_fields=fields
                )
            except Exception as exc:
                synced[sn] = {"ok": False, "message": str(exc)}
        if synced:
            primary["node"] = active_target
            primary["synced"] = synced
        return primary

    def save_group_parameters(
        self,
        node: Node | None,
        target_node: str,
        values: dict[str, Any],
        *,
        timeout_sec: float = 0.8,
    ) -> dict[str, Any]:
        group, active_target, sync_nodes = self.resolve_group(target_node, node)
        fields = group["fields"] if group is not None else None
        apply_res: dict[str, Any] = {"ok": False, "skipped": True}
        if node is not None:
            try:
                apply_res = self.apply_parameters(
                    node,
                    active_target,
                    values,
                    timeout_sec=timeout_sec,
                    schema_fields=fields,
                )
            except Exception as exc:
                apply_res = {"ok": False, "message": str(exc)}
        path = self.overrides.save_node_params(active_target, values)
        for sn in sync_nodes:
            if node is not None:
                try:
                    self.apply_parameters(
                        node, sn, values, timeout_sec=timeout_sec, schema_fields=fields
                    )
                except Exception:
                    pass
            self.overrides.save_node_params(sn, values)
        return {"ok": True, "node": active_target, "overrides_path": str(path), "apply": apply_res}

    def _default_values_for_target(
        self, target_node: str, fields: Sequence[dict[str, Any]]
    ) -> dict[str, Any]:
        defaults: dict[str, Any] = {}
        for f in fields:
            if "default" in f:
                defaults[f["name"]] = f["default"]
        with self._defaults_lock:
            defaults.update(self._factory_defaults.get(target_node, {}))
        return defaults

    def _restore_live_defaults(
        self,
        node: Node | None,
        target_node: str,
        fields: Sequence[dict[str, Any]],
        online_nodes: set[str] | None,
        *,
        timeout_sec: float,
    ) -> dict[str, Any] | None:
        if node is None:
            return None
        if online_nodes is not None and target_node not in online_nodes:
            return None
        defaults = self._default_values_for_target(target_node, fields)
        if not defaults:
            return None
        try:
            return self.apply_parameters(
                node,
                target_node,
                defaults,
                timeout_sec=timeout_sec,
                schema_fields=fields,
                capture_defaults=False,
            )
        except Exception as exc:
            return {"ok": False, "message": str(exc)}

    def reset_parameters(
        self,
        node: Node | None,
        target_node: str = "",
        *,
        timeout_sec: float = 0.8,
    ) -> dict[str, Any]:
        online_nodes = self._online_nodes(node)
        if target_node:
            group, active_target, sync_nodes = self.resolve_group(target_node, node)
            nodes_to_clear = { _normalize_node_name(target_node), active_target, *sync_nodes }
            if group is not None:
                nodes_to_clear.add(group["canonical_node"])
                nodes_to_clear.update(group.get("fallback_nodes", []))
            removed = any([self.overrides.reset_node(n) for n in sorted(nodes_to_clear) if n])
            fields = group["fields"] if group is not None else []
            live_res: dict[str, Any] = {}
            for live_target in [active_target, *sync_nodes]:
                res = self._restore_live_defaults(
                    node, live_target, fields, online_nodes, timeout_sec=timeout_sec
                )
                if res is not None:
                    live_res[live_target] = res
            return {"ok": True, "node": active_target, "removed": removed, "applied": live_res}

        self.overrides.reset_all()
        live_res_all: dict[str, Any] = {}
        for group in self.discover():
            active_target = self._resolve_target_node(group, online_nodes)
            for live_target in [active_target, *group.get("sync_nodes", [])]:
                res = self._restore_live_defaults(
                    node, live_target, group["fields"], online_nodes, timeout_sec=timeout_sec
                )
                if res is not None:
                    live_res_all[live_target] = res
        return {"ok": True, "reset_all": True, "applied": live_res_all}

    def enriched_schemas(self, node: Node | None = None, *, timeout_sec: float = 0.8) -> list[dict[str, Any]]:
        schemas = self.discover()
        saved = self.overrides.load()
        online_nodes = self._online_nodes(node)
        for group in schemas:
            target = self._resolve_target_node(group, online_nodes)
            group["node"] = target
            field_names = [f["name"] for f in group["fields"]]
            node_saved = dict(saved.get(target, {}))
            if not node_saved and group["canonical_node"] != target:
                node_saved = dict(saved.get(group["canonical_node"], {}))
            live_vals: dict[str, Any] = {}
            node_online = False
            is_reachable = online_nodes is None or target in online_nodes
            if node is not None and field_names and is_reachable:
                try:
                    live_vals = self.get_parameters(node, target, field_names, timeout_sec=timeout_sec)
                    node_online = True
                    self._record_factory_defaults(target, live_vals, node_saved.keys())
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
