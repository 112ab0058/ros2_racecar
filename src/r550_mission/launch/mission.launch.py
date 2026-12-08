"""Launch r550_mission L4 Mission State Machine node."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
import yaml


def _launch_nodes(context):
    share = get_package_share_directory('r550_mission')
    with open(os.path.join(share, 'config', 'mission.yaml'), 'r', encoding='utf-8') as fh:
        params = yaml.safe_load(fh)['r550_mission']['ros__parameters']

    def arg(name: str) -> str:
        return context.launch_configurations[name]

    params['use_sim_time'] = arg('use_sim_time').lower() == 'true'
    params['target_laps'] = int(arg('target_laps'))
    params['direction'] = arg('direction')
    params['lookahead_dist_m'] = float(arg('lookahead_dist_m'))
    params['wall_margin_m'] = float(arg('wall_margin_m'))
    params['visual_events_enabled'] = arg('visual_events_enabled').lower() == 'true'

    return [
        Node(
            package='r550_mission',
            executable='mission_node',
            name='r550_mission',
            output='screen',
            parameters=[params],
        )
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('target_laps', default_value='2'),
        DeclareLaunchArgument('direction', default_value='auto'),
        DeclareLaunchArgument('lookahead_dist_m', default_value='0.85'),
        DeclareLaunchArgument('wall_margin_m', default_value='0.16'),
        DeclareLaunchArgument('visual_events_enabled', default_value='false'),
        OpaqueFunction(function=_launch_nodes),
    ])
