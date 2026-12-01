"""Unified launch description for simulated (mock_camera) or live VLM operation."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

from qwen3vl_ros.launch_common import (
    build_forwarded_launch_arguments,
    declare_launch_arguments,
    default_params_file_substitution,
    MOCK_CAMERA_ARG_SPECS,
    VLM_ARG_SPECS,
)


def generate_launch_description() -> LaunchDescription:
    """Build unified launch description with optional mock_camera and vlm_node."""
    pkg_share = FindPackageShare('qwen3vl_ros')

    args = [
        DeclareLaunchArgument(
            'use_mock_camera',
            default_value='true',
            description='Whether to launch the simulated mock_camera node',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params_file_substitution(),
            description='Path to YAML parameter file for vlm_node',
        ),
        *declare_launch_arguments([*MOCK_CAMERA_ARG_SPECS, *VLM_ARG_SPECS]),
    ]

    mock_camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_share, 'launch', 'mock_camera.launch.py'])
        ),
        condition=IfCondition(LaunchConfiguration('use_mock_camera')),
        launch_arguments=build_forwarded_launch_arguments(MOCK_CAMERA_ARG_SPECS).items(),
    )

    vlm_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_share, 'launch', 'vlm.launch.py'])
        ),
        launch_arguments=build_forwarded_launch_arguments(
            VLM_ARG_SPECS,
            extra={'params_file': LaunchConfiguration('params_file')},
        ).items(),
    )

    return LaunchDescription([*args, mock_camera_launch, vlm_launch])
