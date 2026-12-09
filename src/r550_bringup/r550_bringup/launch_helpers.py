"""Shared launch helpers for R550 top-level bringup stacks."""

from __future__ import annotations

import os
from typing import Any, Mapping

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch.actions import IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
import yaml


DEFAULT_VAR_DIR = '/srv/projects/var'


def resolve_overrides_file(raw_arg: str, env: Mapping[str, str] | None = None) -> str:
    """Resolve an explicit overrides_file or fallback to $R550_VAR_DIR/config/overrides.yaml if present."""
    cleaned = raw_arg.strip()
    if cleaned:
        if not os.path.isfile(cleaned):
            raise FileNotFoundError(f'overrides_file does not exist: {cleaned}')
        return cleaned

    environ = os.environ if env is None else env
    var_dir = environ.get('R550_VAR_DIR', '').strip() or DEFAULT_VAR_DIR
    candidate = os.path.join(var_dir, 'config', 'overrides.yaml')
    return candidate if os.path.isfile(candidate) else ''


def load_node_overrides(overrides_path: str) -> dict[str, dict[str, Any]]:
    """Parse ROS 2 YAML parameter overrides keyed by normalized node name (without leading '/')."""
    if not overrides_path:
        return {}
    with open(overrides_path, 'r', encoding='utf-8') as fh:
        data = yaml.safe_load(fh)
    if not isinstance(data, dict):
        return {}

    normalized: dict[str, dict[str, Any]] = {}
    for raw_node, payload in data.items():
        if not isinstance(payload, dict):
            continue
        node_key = str(raw_node).lstrip('/')
        params = payload.get('ros__parameters', payload)
        if isinstance(params, dict):
            normalized[node_key] = dict(params)
    return normalized


def _to_launch_str(value: Any) -> str:
    if isinstance(value, bool):
        return 'true' if value else 'false'
    return str(value)


def apply_node_arg_overrides(
    base_args: dict[str, str],
    node_params: Mapping[str, Any],
    mapping: Mapping[str, str],
) -> dict[str, str]:
    """Return a copy of base_args updated with any matching override values."""
    out = dict(base_args)
    for param_name, arg_name in mapping.items():
        if param_name in node_params:
            out[arg_name] = _to_launch_str(node_params[param_name])
    return out


def launch_arg_was_provided(context: Any, name: str) -> bool:
    """Return True when `name:=value` appears on the ros2 launch command line."""
    prefix = f'{name}:='
    return any(str(token).startswith(prefix) for token in getattr(context, 'argv', ()) or ())


def optional_include_launch(
    package_name: str,
    rel_launch_path: str,
    launch_arguments: Mapping[str, str] | None = None,
) -> list:
    """Include a launch file if the package is installed, else log and skip cleanly."""
    try:
        share = get_package_share_directory(package_name)
    except PackageNotFoundError:
        return [LogInfo(msg=f'{package_name} package not installed; skipping {rel_launch_path}')]

    launch_path = os.path.join(share, rel_launch_path)
    if not os.path.isfile(launch_path):
        return [LogInfo(msg=f'Missing {launch_path}; skipping optional {package_name}')]

    items = list(launch_arguments.items()) if launch_arguments else []
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_path),
            launch_arguments=items,
        )
    ]
