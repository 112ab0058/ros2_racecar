"""Shared launch argument specifications and OpaqueFunction parameter helpers."""

from collections.abc import Iterable
from dataclasses import dataclass
from typing import Any

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


@dataclass(frozen=True)
class LaunchArgSpec:
    """Definition of an optional launch-time node parameter override."""

    name: str
    value_type: type[str | int | float | bool]
    description: str
    default_value: str = ''


MOCK_CAMERA_ARG_SPECS: tuple[LaunchArgSpec, ...] = (
    LaunchArgSpec(
        'media_path',
        str,
        'Optional image or video path to loop (empty for synthetic frames)',
    ),
    LaunchArgSpec('framerate', float, 'Override mock_camera publish rate in Hz'),
    LaunchArgSpec('image_width', int, 'Override mock_camera frame width in pixels'),
    LaunchArgSpec('image_height', int, 'Override mock_camera frame height in pixels'),
    LaunchArgSpec('frame_id', str, 'Override mock_camera header frame_id'),
    LaunchArgSpec('image_topic', str, 'Override camera image topic'),
    LaunchArgSpec('jpeg_quality', int, 'Override mock_camera JPEG encoding quality (1-100)'),
)

VLM_ARG_SPECS: tuple[LaunchArgSpec, ...] = (
    LaunchArgSpec('image_topic', str, 'Override input image topic'),
    LaunchArgSpec('result_topic', str, 'Override output InferenceResult topic'),
    LaunchArgSpec('api_base_url', str, 'Override OpenAI-compatible API base URL'),
    LaunchArgSpec('api_key', str, 'Override OpenAI-compatible API key'),
    LaunchArgSpec('model', str, 'Override VLM model name'),
    LaunchArgSpec('interval', float, 'Override inference interval in seconds'),
    LaunchArgSpec('prompt', str, 'Override English task prompt'),
    LaunchArgSpec('language', str, 'Override output language catalog key'),
    LaunchArgSpec('paused', bool, 'Override initial paused state (true/false)'),
    LaunchArgSpec('history_size', int, 'Override rolling session history size'),
    LaunchArgSpec('max_tokens', int, 'Override maximum completion tokens'),
    LaunchArgSpec('timeout', float, 'Override inference HTTP timeout in seconds'),
    LaunchArgSpec('max_image_size', int, 'Override max longest-side image dimension in pixels'),
    LaunchArgSpec('jpeg_quality', int, 'Override JPEG encoding quality (1-100)'),
    LaunchArgSpec('gradio_port', int, 'Override Gradio server port'),
)


def default_params_file_substitution() -> PathJoinSubstitution:
    """Return the default vlm_params.yaml path inside the installed package share."""
    return PathJoinSubstitution([
        FindPackageShare('qwen3vl_ros'),
        'config',
        'vlm_params.yaml',
    ])


def declare_launch_arguments(specs: Iterable[LaunchArgSpec]) -> list[DeclareLaunchArgument]:
    """Declare unique launch arguments in order from shared LaunchArgSpec entries."""
    seen: set[str] = set()
    declarations: list[DeclareLaunchArgument] = []
    for spec in specs:
        if spec.name in seen:
            continue
        seen.add(spec.name)
        declarations.append(
            DeclareLaunchArgument(
                spec.name,
                default_value=spec.default_value,
                description=spec.description,
            )
        )
    return declarations


def build_forwarded_launch_arguments(
    specs: Iterable[LaunchArgSpec],
    extra: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Build launch_arguments mapping forwarding LaunchConfigurations for Included launches."""
    forwarded: dict[str, Any] = dict(extra) if extra else {}
    for spec in specs:
        forwarded[spec.name] = LaunchConfiguration(spec.name)
    return forwarded


def parse_launch_arg_value(raw: str, value_type: type[str | int | float | bool]) -> Any:
    """Convert a non-empty string launch argument to its target ROS parameter type."""
    if value_type is bool:
        normalized = raw.strip().lower()
        if normalized in ('true', '1', 'yes', 'on'):
            return True
        if normalized in ('false', '0', 'no', 'off'):
            return False
        raise ValueError(f'Invalid boolean launch argument value: {raw!r}')
    if value_type is int:
        return int(raw)
    if value_type is float:
        return float(raw)
    return raw


def collect_non_empty_overrides(
    context: LaunchContext,
    specs: Iterable[LaunchArgSpec],
) -> dict[str, Any]:
    """Collect only explicitly supplied (non-empty) launch arguments as typed overrides."""
    overrides: dict[str, Any] = {}
    for spec in specs:
        raw = LaunchConfiguration(spec.name).perform(context)
        if raw != '':
            overrides[spec.name] = parse_launch_arg_value(raw, spec.value_type)
    return overrides
