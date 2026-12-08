"""Launch description for the read-only r550_vlm sidecar node."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_vlm_node(context: LaunchContext) -> list[Node]:
    params_file = LaunchConfiguration('params_file').perform(context).strip()
    overrides: dict[str, object] = {}

    paused_raw = LaunchConfiguration('paused').perform(context).strip()
    if paused_raw:
        overrides['paused'] = paused_raw.lower() == 'true'

    interval_raw = LaunchConfiguration('interval_sec').perform(context).strip()
    if interval_raw:
        overrides['interval_sec'] = float(interval_raw)

    for str_key in ('api_base_url', 'api_key', 'model', 'language', 'prompt'):
        val = LaunchConfiguration(str_key).perform(context).strip()
        if val:
            overrides[str_key] = val

    parameters: list[str | dict] = []
    if params_file:
        parameters.append(params_file)
    if overrides:
        parameters.append(overrides)

    return [
        Node(
            package='r550_vlm',
            executable='vlm_node',
            name='r550_vlm',
            output='screen',
            parameters=parameters,
        )
    ]


def generate_launch_description() -> LaunchDescription:
    """Build launch description for r550_vlm with params_file and optional overrides."""
    default_params = os.path.join(
        get_package_share_directory('r550_vlm'),
        'config',
        'vlm_params.yaml',
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Path to YAML parameter file for r550_vlm',
        ),
        DeclareLaunchArgument('paused', default_value=''),
        DeclareLaunchArgument('interval_sec', default_value=''),
        DeclareLaunchArgument('api_base_url', default_value=''),
        DeclareLaunchArgument('api_key', default_value=''),
        DeclareLaunchArgument('model', default_value=''),
        DeclareLaunchArgument('language', default_value=''),
        DeclareLaunchArgument('prompt', default_value=''),
        OpaqueFunction(function=_launch_vlm_node),
    ])
