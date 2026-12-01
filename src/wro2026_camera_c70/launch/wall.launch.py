"""
C70 wall node (READ ONLY: camera only).

ros2 launch wro2026_camera_c70 wall.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_nodes(context):
    """Build the c70_wall Node with optional image_rate override."""
    config = os.path.join(
        get_package_share_directory('wro2026_camera_c70'),
        'config',
        'c70_wall.yaml',
    )
    params = [config]
    raw_rate = LaunchConfiguration('image_rate').perform(context).strip()
    if raw_rate:
        params.append({'image_rate': float(raw_rate)})
    return [
        Node(
            package='wro2026_camera_c70',
            executable='wall_node',
            name='c70_wall',
            output='screen',
            parameters=params,
        ),
    ]


def generate_launch_description():
    """Return the LaunchDescription for the C70 wall node."""
    return LaunchDescription([
        DeclareLaunchArgument(
            'image_rate',
            default_value='',
            description='Optional override for c70_wall image_rate (Hz); empty keeps YAML.',
        ),
        OpaqueFunction(function=_launch_nodes),
    ])
