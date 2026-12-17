"""Top-level Gazebo simulation stack launch description for R550."""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetParametersFromFile

from r550_bringup.launch_helpers import (
    apply_node_arg_overrides,
    load_node_overrides,
    optional_include_launch,
    resolve_overrides_file,
)


def _sim_stack_actions(context) -> list:
    arg = context.launch_configurations
    overrides_file = resolve_overrides_file(arg['overrides_file'])
    node_overrides = load_node_overrides(overrides_file)

    sim_share = get_package_share_directory('r550_sim')
    nav_share = get_package_share_directory('r550_navigation')
    mission_share = get_package_share_directory('r550_mission')

    actions: list = []
    if overrides_file:
        actions.append(SetParametersFromFile(overrides_file))

    sim_args = apply_node_arg_overrides(
        {
            'headless': arg['headless'],
            'world': arg['world'],
            'x': arg['x'],
            'y': arg['y'],
            'yaw': arg['yaw'],
            'publish_odom_tf': 'false',
            'launch_safety_gate': 'true',
        },
        node_overrides.get('r550_lidar', {}),
        {'mask_sectors_deg': 'mask_sectors_deg'},
    )
    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(sim_share, 'launch', 'sim.launch.py')
            ),
            launch_arguments=list(sim_args.items()),
        )
    )

    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav_share, 'launch', 'navigation.launch.py')
            ),
            launch_arguments=[
                ('use_sim_time', 'true'),
                ('overrides_file', overrides_file),
            ],
        )
    )

    mission_args = apply_node_arg_overrides(
        {
            'use_sim_time': 'true',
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
                {'use_sim_time': 'true', 'paused': arg['vlm_paused']},
            )
        )

    if arg['launch_hsv'].lower() == 'true':
        actions.extend(
            optional_include_launch(
                'r550_hsv',
                os.path.join('launch', 'hsv.launch.py'),
                {'use_sim_time': 'true', 'overrides_file': overrides_file},
            )
        )

    if arg['launch_fusion'].lower() == 'true':
        actions.extend(
            optional_include_launch(
                'r550_fusion',
                os.path.join('launch', 'fusion.launch.py'),
                {'use_sim_time': 'true', 'overrides_file': overrides_file},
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
                parameters=[{'use_sim_time': True}],
            )
        )

    return actions


def generate_launch_description() -> LaunchDescription:
    """Create the LaunchDescription for the R550 Gazebo simulation stack."""
    return LaunchDescription([
        DeclareLaunchArgument(
            'headless',
            default_value='true',
            description='Run Gazebo in headless mode.',
        ),
        DeclareLaunchArgument(
            'world',
            default_value='track',
            description='Simulation world preset (track, obstacles) or SDF path.',
        ),
        DeclareLaunchArgument('x', default_value='-0.60', description='Initial robot X (m).'),
        DeclareLaunchArgument('y', default_value='-0.55', description='Initial robot Y (m).'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='Initial robot yaw (rad).'),
        DeclareLaunchArgument(
            'overrides_file',
            default_value='',
            description='Parameter overrides YAML (defaults to $R550_VAR_DIR/config/overrides.yaml if present).',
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
        OpaqueFunction(function=_sim_stack_actions),
    ])
