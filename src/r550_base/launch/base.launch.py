"""Launch r550_base hardware driver or sim safety_gate_node."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
import yaml

DEFAULT_PORT = '/dev/serial/by-id/usb-WCH.CN_USB_Single_Serial_0002-if00'


def _launch_nodes(context):
    share = get_package_share_directory('r550_base')
    with open(os.path.join(share, 'config', 'r550_base.yaml'), 'r', encoding='utf-8') as fh:
        params = yaml.safe_load(fh)['r550_base']['ros__parameters']

    def arg(name: str) -> str:
        return context.launch_configurations[name]

    sim_mode = arg('sim_mode').lower() == 'true'
    use_sim_time = arg('use_sim_time').lower() == 'true' or sim_mode

    params['use_sim_time'] = use_sim_time
    params['enable_commands'] = arg('enable_commands').lower() == 'true'
    params['max_vx'] = float(arg('max_vx'))
    params['max_run_time'] = float(arg('max_run_time'))
    params['min_battery_voltage'] = float(arg('min_battery_voltage'))
    params['publish_tf'] = arg('publish_tf').lower() == 'true'

    if sim_mode:
        safety_keys = {
            'use_sim_time',
            'enable_commands',
            'command_rate',
            'cmd_timeout',
            'feedback_timeout',
            'teleop_heartbeat_timeout',
            'auto_heartbeat_timeout',
            'max_vx',
            'max_reverse_vx',
            'max_wz',
            'max_accel',
            'min_steer_vx',
            'min_turn_radius_left',
            'min_turn_radius_right',
            'straight_trim',
            'min_battery_voltage',
            'battery_hysteresis',
            'battery_filter_time',
            'max_run_time',
        }
        sim_params = {k: v for k, v in params.items() if k in safety_keys}
        return [
            Node(
                package='r550_base',
                executable='safety_gate_node',
                name='r550_base',
                output='screen',
                parameters=[sim_params],
            )
        ]

    params['port'] = arg('port')
    return [
        Node(
            package='r550_base',
            executable='base_node',
            name='r550_base',
            output='screen',
            parameters=[params],
        )
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sim_mode', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('port', default_value=DEFAULT_PORT),
        DeclareLaunchArgument('enable_commands', default_value='false'),
        DeclareLaunchArgument('max_vx', default_value='0.3'),
        DeclareLaunchArgument('max_run_time', default_value='0.0'),
        DeclareLaunchArgument('min_battery_voltage', default_value='10.5'),
        DeclareLaunchArgument('publish_tf', default_value='true'),
        OpaqueFunction(function=_launch_nodes),
    ])
