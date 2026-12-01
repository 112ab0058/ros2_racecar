"""Launch description for the Qwen3-VL inference node."""

from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from qwen3vl_ros.launch_common import (
    collect_non_empty_overrides,
    declare_launch_arguments,
    default_params_file_substitution,
    VLM_ARG_SPECS,
)


def _launch_vlm_node(context: LaunchContext) -> list[Node]:
    params_file = LaunchConfiguration('params_file').perform(context)
    overrides = collect_non_empty_overrides(context, VLM_ARG_SPECS)

    parameters: list[str | dict] = []
    if params_file:
        parameters.append(params_file)
    if overrides:
        parameters.append(overrides)

    return [
        Node(
            package='qwen3vl_ros',
            executable='vlm_node',
            name='vlm_node',
            output='screen',
            parameters=parameters,
        )
    ]


def generate_launch_description() -> LaunchDescription:
    """Build launch description for vlm_node with params_file and optional overrides."""
    args = [
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params_file_substitution(),
            description='Path to YAML parameter file for vlm_node',
        ),
        *declare_launch_arguments(VLM_ARG_SPECS),
    ]
    return LaunchDescription([*args, OpaqueFunction(function=_launch_vlm_node)])
