"""Standalone launch description for the CompressedImage mock_camera node."""

from launch import LaunchContext, LaunchDescription
from launch.actions import OpaqueFunction
from launch_ros.actions import Node

from qwen3vl_ros.launch_common import (
    collect_non_empty_overrides,
    declare_launch_arguments,
    MOCK_CAMERA_ARG_SPECS,
)


def _launch_mock_camera_node(context: LaunchContext) -> list[Node]:
    overrides = collect_non_empty_overrides(context, MOCK_CAMERA_ARG_SPECS)
    parameters = [overrides] if overrides else []
    return [
        Node(
            package='qwen3vl_ros',
            executable='mock_camera',
            name='mock_camera',
            output='screen',
            parameters=parameters,
        )
    ]


def generate_launch_description() -> LaunchDescription:
    """Build launch description for mock_camera with optional parameter overrides."""
    return LaunchDescription([
        *declare_launch_arguments(MOCK_CAMERA_ARG_SPECS),
        OpaqueFunction(function=_launch_mock_camera_node),
    ])
