"""Top-level real-car ROS 2 stack launch description for R550."""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetParametersFromFile

from r550_bringup.launch_helpers import (
    apply_node_arg_overrides,
    launch_arg_was_provided,
    load_node_overrides,
    optional_include_launch,
    resolve_overrides_file,
)


DEFAULT_BASE_PORT = '/dev/serial/by-id/usb-WCH.CN_USB_Single_Serial_0002-if00'
DEFAULT_LIDAR_PORT = '/dev/serial/by-id/usb-WCH.CN_USB_Single_Serial_0001-if00'


def _real_stack_actions(context) -> list:
    arg = context.launch_configurations
    overrides_file = resolve_overrides_file(arg['overrides_file'])
    node_overrides = load_node_overrides(overrides_file)

    bringup_share = get_package_share_directory('r550_bringup')
    desc_share = get_package_share_directory('r550_description')
    base_share = get_package_share_directory('r550_base')
    lidar_share = get_package_share_directory('r550_lidar')
    nav_share = get_package_share_directory('r550_navigation')
    mission_share = get_package_share_directory('r550_mission')

    actions: list = []
    if overrides_file:
        actions.append(SetParametersFromFile(overrides_file))

    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(desc_share, 'launch', 'description.launch.py')
            ),
            launch_arguments=[('use_sim_time', 'false')],
        )
    )

    base_args = apply_node_arg_overrides(
        {
            'sim_mode': 'false',
            'use_sim_time': 'false',
            'publish_tf': 'false',
            'enable_commands': arg['enable_commands'],
            'port': arg['base_port'],
        },
        node_overrides.get('r550_base', {}),
        {
            'enable_commands': 'enable_commands',
            'max_vx': 'max_vx',
            'min_battery_voltage': 'min_battery_voltage',
            'port': 'port',
        },
    )
    if launch_arg_was_provided(context, 'enable_commands'):
        base_args['enable_commands'] = arg['enable_commands']
    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(base_share, 'launch', 'base.launch.py')
            ),
            launch_arguments=list(base_args.items()),
        )
    )

    lidar_args = apply_node_arg_overrides(
        {'port': arg['lidar_port']},
        node_overrides.get('r550_lidar', {}),
        {'port': 'port'},
    )
    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(lidar_share, 'launch', 'lidar.launch.py')
            ),
            launch_arguments=list(lidar_args.items()),
        )
    )

    if arg['launch_camera'].lower() == 'true':
        usb_cam_yaml = os.path.join(bringup_share, 'config', 'usb_cam.yaml')
        opt_overrides = [overrides_file] if overrides_file else []
        actions.append(
            Node(
                package='usb_cam',
                executable='usb_cam_node_exe',
                name='usb_cam',
                output='screen',
                parameters=[usb_cam_yaml, *opt_overrides],
                remappings=[
                    ('image_raw', '/camera/image_raw'),
                    ('image_raw/compressed', '/camera/image/compressed'),
                    ('camera_info', '/camera/camera_info'),
                ],
            )
        )

    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav_share, 'launch', 'navigation.launch.py')
            ),
            launch_arguments=[
                ('use_sim_time', 'false'),
                ('overrides_file', overrides_file),
            ],
        )
    )

    mission_args = apply_node_arg_overrides(
        {
            'use_sim_time': 'false',
            'target_laps': arg['target_laps'],
            'direction': arg['direction'],
            'visual_events_enabled': arg['visual_events_enabled'],
        },
        node_overrides.get('r550_mission', {}),
        {
            'target_laps': 'target_laps',
            'direction': 'direction',
            'lookahead_dist_m': 'lookahead_dist_m',
            'wall_margin_m': 'wall_margin_m',
            'visual_events_enabled': 'visual_events_enabled',
        },
    )
    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(mission_share, 'launch', 'mission.launch.py')
            ),
            launch_arguments=list(mission_args.items()),
        )
    )

    if arg['launch_vlm'].lower() == 'true':
        actions.extend(
            optional_include_launch(
                'r550_vlm',
                os.path.join('launch', 'vlm.launch.py'),
                {'use_sim_time': 'false', 'paused': arg['vlm_paused']},
            )
        )

    if arg['launch_hsv'].lower() == 'true':
        actions.extend(
            optional_include_launch(
                'r550_hsv',
                os.path.join('launch', 'hsv.launch.py'),
                {'use_sim_time': 'false', 'overrides_file': overrides_file},
            )
        )

    if arg['launch_fusion'].lower() == 'true':
        actions.extend(
            optional_include_launch(
                'r550_fusion',
                os.path.join('launch', 'fusion.launch.py'),
                {'use_sim_time': 'false', 'overrides_file': overrides_file},
            )
        )

    if arg['launch_web'].lower() == 'true':
        actions.extend(
            optional_include_launch(
                'r550_web',
                os.path.join('launch', 'web.launch.py'),
            )
        )

    if arg['launch_foxglove'].lower() == 'true':
        actions.append(
            Node(
                package='foxglove_bridge',
                executable='foxglove_bridge',
                name='foxglove_bridge',
                output='screen',
                parameters=[{'use_sim_time': False}],
            )
        )

    return actions


def generate_launch_description() -> LaunchDescription:
    """Create the LaunchDescription for the R550 real-car stack."""
    return LaunchDescription([
        DeclareLaunchArgument(
            'overrides_file',
            default_value='',
            description='Parameter overrides YAML (defaults to $R550_VAR_DIR/config/overrides.yaml if present).',
        ),
        DeclareLaunchArgument(
            'enable_commands',
            default_value='false',
            description='Enable motor command output on r550_base safety gate (default false for CLI safety).',
        ),
        DeclareLaunchArgument(
            'base_port',
            default_value=DEFAULT_BASE_PORT,
            description='C30D serial device path.',
        ),
        DeclareLaunchArgument(
            'lidar_port',
            default_value=DEFAULT_LIDAR_PORT,
            description='LSLIDAR N10P serial device path.',
        ),
        DeclareLaunchArgument(
            'launch_camera',
            default_value='true',
            description='Launch official usb_cam node for C70 camera.',
        ),
        DeclareLaunchArgument(
            'launch_vlm',
            default_value='true',
            description='Include read-only r550_vlm sidecar if installed.',
        ),
        DeclareLaunchArgument(
            'vlm_paused',
            default_value='true',
            description='Start r550_vlm paused to avoid VRAM allocation on startup.',
        ),
        DeclareLaunchArgument(
            'launch_hsv',
            default_value='true',
            description='Include r550_hsv color detection node if installed.',
        ),
        DeclareLaunchArgument(
            'launch_fusion',
            default_value='true',
            description='Include r550_fusion 3D LiDAR-camera fusion node if installed.',
        ),
        DeclareLaunchArgument(
            'launch_web',
            default_value='false',
            description='Include r550_web console if requested.',
        ),
        DeclareLaunchArgument(
            'launch_foxglove',
            default_value='false',
            description='Launch foxglove_bridge WebSocket node for debugging.',
        ),
        DeclareLaunchArgument(
            'target_laps',
            default_value='2',
            description='Target lap count for r550_mission.',
        ),
        DeclareLaunchArgument(
            'direction',
            default_value='auto',
            description='Lap direction (auto, ccw, cw).',
        ),
        DeclareLaunchArgument(
            'visual_events_enabled',
            default_value='false',
            description='Enable Stage-2 visual trigger states in r550_mission.',
        ),
        OpaqueFunction(function=_real_stack_actions),
    ])
