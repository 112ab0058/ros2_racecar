"""Launch description for the r550_fusion L2 LiDAR-camera 3D fusion node."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_fusion_node(context: LaunchContext) -> list[Node]:
    params_file = LaunchConfiguration('params_file').perform(context).strip()
    overrides_file = LaunchConfiguration('overrides_file').perform(context).strip()
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).strip().lower() == 'true'

    parameters: list[str | dict] = []
    if params_file:
        parameters.append(params_file)
    if overrides_file:
        if not os.path.isfile(overrides_file):
            raise FileNotFoundError(f'overrides_file does not exist: {overrides_file}')
        # Applied after the package defaults so persisted console tuning wins.
        parameters.append(overrides_file)
    parameters.append({'use_sim_time': use_sim_time})

    return [
        Node(
            package='r550_fusion',
            executable='fusion_node',
            name='r550_fusion',
            output='screen',
            parameters=parameters,
        )
    ]


def generate_launch_description() -> LaunchDescription:
    """Build launch description for r550_fusion with params_file and use_sim_time."""
    default_params = os.path.join(
        get_package_share_directory('r550_fusion'),
        'config',
        'fusion.yaml',
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Path to YAML parameter file for r550_fusion',
        ),
        DeclareLaunchArgument(
            'overrides_file',
            default_value='',
            description='Optional persisted parameter overrides YAML applied after params_file.',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use the Gazebo simulation clock.',
        ),
        OpaqueFunction(function=_launch_fusion_node),
    ])
