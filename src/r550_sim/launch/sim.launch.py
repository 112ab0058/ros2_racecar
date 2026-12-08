"""Launch R550 Ackermann simulation in Gazebo Harmonic (SIMULATION ONLY)."""

from __future__ import annotations

from collections.abc import Mapping
import os
from pathlib import Path
import re
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def build_model_sdf(path: str, steer_p_gain: str = '') -> str:
    """Return model SDF text with optional steer_p_gain override applied."""
    with open(path, encoding='utf-8') as f:
        text = f.read()
    if steer_p_gain:
        gain = float(steer_p_gain)
        if '<steer_p_gain>' in text:
            text = re.sub(
                r'<steer_p_gain>[^<]*</steer_p_gain>',
                f'<steer_p_gain>{gain:g}</steer_p_gain>',
                text,
                count=1,
            )
        elif '<wheel_base>' in text:
            text = text.replace(
                '<wheel_base>',
                f'<steer_p_gain>{gain:g}</steer_p_gain>\n      <wheel_base>',
                1,
            )
        else:
            raise RuntimeError(f'Missing <wheel_base> in {path}')
    return text


def parse_obstacles(raw: str) -> list[tuple[float, float]]:
    """Parse semicolon-separated 'x,y;x,y' obstacle coordinates."""
    out: list[tuple[float, float]] = []
    for item in raw.replace(' ', '').split(';'):
        if item:
            x_s, y_s = item.split(',')
            out.append((float(x_s), float(y_s)))
    return out


def obstacle_sdf(idx: int, x: float, y: float, size: tuple[float, float, float]) -> str:
    """Return SDF XML for one static obstacle box standing on the track floor."""
    sx, sy, sz = size
    geom = f'<geometry><box><size>{sx:g} {sy:g} {sz:g}</size></box></geometry>'
    return (
        f'<?xml version="1.0"?><sdf version="1.10"><model name="obstacle_{idx}">'
        f'<static>true</static><pose>{x:g} {y:g} {sz / 2.0:g} 0 0 0</pose>'
        f'<link name="link"><collision name="c">{geom}</collision>'
        f'<visual name="v">{geom}<material><ambient>0.8 0.1 0.1 1</ambient>'
        f'<diffuse>0.9 0.1 0.1 1</diffuse></material></visual></link></model></sdf>'
    )


def resolve_world_path(share_dir: str, world_arg: str) -> str:
    """Resolve 'track', 'obstacles', or an explicit SDF world file path."""
    if world_arg == 'track':
        return os.path.join(share_dir, 'worlds', 'r550_track.sdf')
    if world_arg == 'obstacles':
        return os.path.join(share_dir, 'worlds', 'r550_track_obstacles.sdf')
    return world_arg


def _world_name_from_sdf(world_path: str) -> str:
    root = ET.parse(world_path).getroot()
    world_el = root.find('world')
    if world_el is None or 'name' not in world_el.attrib:
        raise RuntimeError(f'No <world name="..."> element in {world_path}')
    return world_el.attrib['name']


def has_gui_display(env: Mapping[str, str] | None = None) -> bool:
    """Return True if a reachable X11 or Wayland display socket is configured."""
    env_map = os.environ if env is None else env
    display = (env_map.get('DISPLAY') or '').strip()
    if display and ':' in display:
        host, _, rest = display.partition(':')
        if host:
            return True
        disp_num = rest.split('.', 1)[0]
        if disp_num and Path(f'/tmp/.X11-unix/X{disp_num}').exists():
            return True

    wayland = (env_map.get('WAYLAND_DISPLAY') or '').strip()
    xdg_runtime = (env_map.get('XDG_RUNTIME_DIR') or '').strip()
    if wayland and xdg_runtime and (Path(xdg_runtime) / wayland).exists():
        return True

    return False


def _sim_actions(context) -> list:
    share_dir = get_package_share_directory('r550_sim')
    desc_share = get_package_share_directory('r550_description')
    arg = context.launch_configurations

    world_path = resolve_world_path(share_dir, arg['world'])
    world_name = _world_name_from_sdf(world_path)

    headless = arg['headless'].lower() == 'true'
    extra_actions: list = []
    if not headless and not has_gui_display():
        headless = True
        extra_actions.append(
            LogInfo(
                msg=(
                    'headless:=false requested, but no X11 (/tmp/.X11-unix) or Wayland '
                    'display socket is available in the container (WSLg GUI requires '
                    'running via WSL with /tmp/.X11-unix mounted). Falling back cleanly '
                    'to -r -s --headless-rendering.'
                )
            )
        )
    gz_flags = '-r -s --headless-rendering ' if headless else '-r '
    if arg['seed']:
        gz_flags += f"--seed {int(arg['seed'])} "

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': gz_flags + world_path,
            'on_exit_shutdown': 'true',
        }.items(),
    )

    model_path = os.path.join(share_dir, 'models', 'r550', 'model.sdf')
    model_xml = build_model_sdf(model_path, arg['steer_p_gain'])
    spawn_car = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-world', world_name,
            '-name', 'r550',
            '-string', model_xml,
            '-x', arg['x'],
            '-y', arg['y'],
            '-z', arg['z'],
            '-Y', arg['yaw'],
        ],
    )

    obs_dims = tuple(float(v) for v in arg['obstacle_size'].split(','))
    spawn_obstacles = [
        Node(
            package='ros_gz_sim',
            executable='create',
            output='screen',
            arguments=[
                '-world', world_name,
                '-name', f'obstacle_{idx}',
                '-string', obstacle_sdf(idx, ox, oy, obs_dims),
            ],
        )
        for idx, (ox, oy) in enumerate(parse_obstacles(arg['obstacles']))
    ]

    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        parameters=[
            {
                'config_file': os.path.join(share_dir, 'config', 'bridge.yaml'),
                'use_sim_time': True,
            }
        ],
    )

    with open(os.path.join(desc_share, 'urdf', 'r550.urdf'), encoding='utf-8') as f:
        urdf_xml = f.read()

    robot_state_pub = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': urdf_xml, 'use_sim_time': True}],
    )

    sim_bridge = Node(
        package='r550_sim',
        executable='sim_bridge_node',
        output='screen',
        parameters=[
            {
                'use_sim_time': True,
                'publish_odom_tf': arg['publish_odom_tf'].lower() == 'true',
                'gyro_scale': float(arg['gyro_scale']),
                'odom_vx_scale': float(arg['odom_vx_scale']),
                'mask_sectors_deg': arg['mask_sectors_deg'],
                'sim_battery_voltage': float(arg['sim_battery_voltage']),
            }
        ],
    )

    actions: list = [
        *extra_actions,
        gz_sim,
        spawn_car,
        *spawn_obstacles,
        gz_bridge,
        robot_state_pub,
        sim_bridge,
    ]

    if arg['launch_safety_gate'].lower() == 'true':
        actions.append(
            Node(
                package='r550_base',
                executable='safety_gate_node',
                name='safety_gate_node',
                output='screen',
                parameters=[{'use_sim_time': True, 'enable_commands': True}],
            )
        )

    return actions


def generate_launch_description() -> LaunchDescription:
    """Generate the R550 Gazebo Harmonic simulation LaunchDescription."""
    share_dir = get_package_share_directory('r550_sim')
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='true'),
        DeclareLaunchArgument('world', default_value='track'),
        DeclareLaunchArgument('x', default_value='-0.60'),
        DeclareLaunchArgument('y', default_value='-0.55'),
        DeclareLaunchArgument('z', default_value='0.04'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('seed', default_value=''),
        DeclareLaunchArgument('steer_p_gain', default_value='20.0'),
        DeclareLaunchArgument('obstacles', default_value=''),
        DeclareLaunchArgument('obstacle_size', default_value='0.05,0.05,0.20'),
        DeclareLaunchArgument('publish_odom_tf', default_value='false'),
        DeclareLaunchArgument('gyro_scale', default_value='1.0'),
        DeclareLaunchArgument('odom_vx_scale', default_value='1.0'),
        DeclareLaunchArgument('mask_sectors_deg', default_value=''),
        DeclareLaunchArgument('sim_battery_voltage', default_value='12.0'),
        DeclareLaunchArgument('launch_safety_gate', default_value='true'),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(share_dir, 'models')),
        OpaqueFunction(function=_sim_actions),
    ])
