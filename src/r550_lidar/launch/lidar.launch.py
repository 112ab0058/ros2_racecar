"""Launch file for the read-only LSLIDAR N10P ROS 2 node."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


DEFAULT_PORT = '/dev/serial/by-id/usb-WCH.CN_USB_Single_Serial_0001-if00'


def generate_launch_description():
    """Return LaunchDescription starting r550_lidar with config/n10p.yaml."""
    config = os.path.join(
        get_package_share_directory('r550_lidar'),
        'config',
        'n10p.yaml',
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            'port',
            default_value=DEFAULT_PORT,
            description='LSLIDAR N10P serial device path (read-only)',
        ),
        Node(
            package='r550_lidar',
            executable='lidar_node',
            name='r550_lidar',
            output='screen',
            parameters=[config, {'port': LaunchConfiguration('port')}],
        ),
    ])
