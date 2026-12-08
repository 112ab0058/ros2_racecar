"""Launch L2 EKF + Online SLAM and L3 Ackermann Nav2 for R550."""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch_ros.actions import LifecycleNode, Node
from launch_ros.descriptions import ParameterFile


def _launch_nodes(context) -> list:
    share = get_package_share_directory('r550_navigation')
    arg = context.launch_configurations

    use_sim_time = arg['use_sim_time'].lower() == 'true'
    autostart = arg['autostart'].lower() == 'true'
    overrides_file = arg['overrides_file'].strip()
    if overrides_file and not os.path.isfile(overrides_file):
        raise FileNotFoundError(f'overrides_file does not exist: {overrides_file}')

    ekf_yaml = os.path.join(share, 'config', 'ekf.yaml')
    slam_yaml = os.path.join(share, 'config', 'slam_toolbox.yaml')
    nav2_yaml = ParameterFile(
        os.path.join(share, 'config', 'nav2_r550.yaml'),
        allow_substs=True,
    )
    bt_xml = os.path.join(share, 'config', 'bt_r550_nav_to_pose.xml')

    opt_overrides = [overrides_file] if overrides_file else []

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_yaml, *opt_overrides, {'use_sim_time': use_sim_time}],
    )

    slam_node = LifecycleNode(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        namespace='',
        output='screen',
        parameters=[
            slam_yaml,
            *opt_overrides,
            {'use_sim_time': use_sim_time, 'use_lifecycle_manager': True},
        ],
    )

    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=[nav2_yaml, *opt_overrides, {'use_sim_time': use_sim_time}],
        remappings=[('cmd_vel', '/cmd_vel_nav')],
    )

    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[nav2_yaml, *opt_overrides, {'use_sim_time': use_sim_time}],
    )

    behavior_server = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        parameters=[nav2_yaml, *opt_overrides, {'use_sim_time': use_sim_time}],
        remappings=[('cmd_vel', '/cmd_vel_nav')],
    )

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[
            nav2_yaml,
            {'default_nav_to_pose_bt_xml': bt_xml},
            *opt_overrides,
            {'use_sim_time': use_sim_time},
        ],
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[
            {
                'use_sim_time': use_sim_time,
                'autostart': autostart,
                'node_names': [
                    'slam_toolbox',
                    'controller_server',
                    'planner_server',
                    'behavior_server',
                    'bt_navigator',
                ],
                'bond_timeout': 4.0,
            }
        ],
    )

    return [
        ekf_node,
        slam_node,
        controller_server,
        planner_server,
        behavior_server,
        bt_navigator,
        lifecycle_manager,
    ]


def generate_launch_description() -> LaunchDescription:
    """Generate the R550 navigation LaunchDescription."""
    return LaunchDescription([
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation (/clock) time if true',
        ),
        DeclareLaunchArgument(
            'overrides_file',
            default_value='',
            description='Optional YAML parameter overrides file',
        ),
        DeclareLaunchArgument(
            'autostart',
            default_value='true',
            description='Automatically configure and activate navigation lifecycle nodes',
        ),
        OpaqueFunction(function=_launch_nodes),
    ])
