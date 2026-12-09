"""Tests for r550_bringup camera configs, overrides resolution, and launch stacks."""

from __future__ import annotations

import ast
import importlib.util
import os
import pathlib
import subprocess

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node
import pytest
import yaml


PKG_ROOT = pathlib.Path(__file__).resolve().parent.parent
REPO_ROOT = PKG_ROOT.parent.parent
CONFIG_DIR = PKG_ROOT / 'config'
LAUNCH_DIR = PKG_ROOT / 'launch'


def _load_yaml(path: pathlib.Path) -> dict:
    assert path.is_file(), f'Missing config file: {path}'
    with path.open('r', encoding='utf-8') as fh:
        data = yaml.safe_load(fh)
    assert isinstance(data, dict), f'Expected dict YAML in {path}'
    return data


def test_package_static_isolation_and_runtime_list() -> None:
    """No cross-package r550_* Python imports, cv_bridge, gradio, or ground_truth."""
    py_files = list((PKG_ROOT / 'r550_bringup').rglob('*.py')) + list(LAUNCH_DIR.glob('*.py'))
    for py_path in py_files:
        text = py_path.read_text(encoding='utf-8')
        assert 'ground_truth' not in text, f'Forbidden ground_truth reference in {py_path}'
        tree = ast.parse(text, filename=str(py_path))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    top = alias.name.split('.')[0]
                    assert not top.startswith('r550_') or top == 'r550_bringup'
                    assert top not in ('cv_bridge', 'gradio')
            elif isinstance(node, ast.ImportFrom) and node.module:
                top = node.module.split('.')[0]
                assert not top.startswith('r550_') or top == 'r550_bringup'
                assert top not in ('cv_bridge', 'gradio')

    runtime_txt = REPO_ROOT / 'tools' / 'runtime_packages.txt'
    pkgs = [
        line.strip()
        for line in runtime_txt.read_text(encoding='utf-8').splitlines()
        if line.strip() and not line.strip().startswith('#')
    ]
    assert 'r550_bringup' in pkgs
    assert 'r550_sim' not in pkgs


def test_c70_intrinsics_match_reference_baseline() -> None:
    """c70_ost_1280x720.yaml matches empirical 1280x720 checkerboard calibration."""
    cal = _load_yaml(CONFIG_DIR / 'c70_ost_1280x720.yaml')

    assert cal['image_width'] == 1280
    assert cal['image_height'] == 720
    assert cal['camera_name'] == 'c70'
    assert cal['distortion_model'] == 'plumb_bob'

    assert cal['camera_matrix']['rows'] == 3
    assert cal['camera_matrix']['cols'] == 3
    assert cal['camera_matrix']['data'] == pytest.approx(
        [822.81496, 0.0, 584.22601, 0.0, 819.18716, 400.34584, 0.0, 0.0, 1.0]
    )

    assert cal['distortion_coefficients']['rows'] == 1
    assert cal['distortion_coefficients']['cols'] == 5
    assert cal['distortion_coefficients']['data'] == pytest.approx(
        [-0.42435401, 0.19541575, -0.00017136702, 0.0044616257, -0.048002669]
    )

    assert cal['rectification_matrix']['rows'] == 3
    assert cal['rectification_matrix']['cols'] == 3
    assert cal['rectification_matrix']['data'] == pytest.approx(
        [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    )

    assert cal['projection_matrix']['rows'] == 3
    assert cal['projection_matrix']['cols'] == 4
    assert cal['projection_matrix']['data'] == pytest.approx(
        [695.42261, 0.0, 690.94928, 0.0, 0.0, 818.04938, 399.7898, 0.0, 0.0, 0.0, 1.0, 0.0]
    )


def test_usb_cam_yaml_parameters_and_node_acceptance() -> None:
    """usb_cam.yaml matches ros-jazzy-usb-cam parameter schema and passes usb_cam_node_exe."""
    cfg = _load_yaml(CONFIG_DIR / 'usb_cam.yaml')
    root_key = '/**' if '/**' in cfg else 'usb_cam'
    params = cfg[root_key]['ros__parameters']

    assert params['video_device'] == '/dev/video0'
    assert params['image_width'] == 1280
    assert params['image_height'] == 720
    assert isinstance(params['framerate'], float) and params['framerate'] == pytest.approx(30.0)
    assert params['io_method'] == 'mmap'
    assert params['frame_id'] == 'camera_optical_frame'
    assert params['pixel_format'] in ('raw_mjpeg', 'mjpeg2rgb')
    assert params['camera_name'] == 'c70'
    assert params['camera_info_url'] == 'package://r550_bringup/config/c70_ost_1280x720.yaml'

    allowed_keys = {
        'video_device', 'framerate', 'io_method', 'frame_id', 'pixel_format',
        'av_device_format', 'image_width', 'image_height', 'camera_name',
        'camera_info_url', 'brightness', 'contrast', 'saturation', 'sharpness',
        'gain', 'auto_white_balance', 'white_balance', 'autoexposure',
        'exposure', 'autofocus', 'focus',
    }
    assert set(params.keys()).issubset(allowed_keys)

    # Validate parameter parsing & calibration URL resolution against actual usb_cam_node_exe
    installed_yaml = (
        pathlib.Path(
            subprocess.check_output(
                ['ros2', 'pkg', 'prefix', 'r550_bringup'], text=True
            ).strip()
        )
        / 'share'
        / 'r550_bringup'
        / 'config'
        / 'usb_cam.yaml'
    )
    proc = subprocess.run(
        [
            'ros2', 'run', 'usb_cam', 'usb_cam_node_exe',
            '--ros-args', '--params-file', str(installed_yaml),
        ],
        capture_output=True,
        text=True,
        timeout=10,
    )
    combined = proc.stdout + '\n' + proc.stderr
    assert 'InvalidParameterTypeException' not in combined
    assert 'does not match' not in combined
    assert 'camera_name value: c70' in combined
    assert 'framerate: 30.000000' in combined
    assert 'package://r550_bringup/config/c70_ost_1280x720.yaml' in combined


def test_overrides_resolution_and_node_arg_forwarding(tmp_path: pathlib.Path) -> None:
    """Overrides resolve from R550_VAR_DIR if present, reject missing explicit paths, and forward args."""
    from r550_bringup.launch_helpers import (
        apply_node_arg_overrides,
        load_node_overrides,
        resolve_overrides_file,
    )

    # Empty arg + missing default var file -> ''
    empty_var = tmp_path / 'var_empty'
    assert resolve_overrides_file('', env={'R550_VAR_DIR': str(empty_var)}) == ''

    # Empty arg + existing $R550_VAR_DIR/config/overrides.yaml -> resolved path
    var_dir = tmp_path / 'var'
    cfg_dir = var_dir / 'config'
    cfg_dir.mkdir(parents=True)
    ovr = cfg_dir / 'overrides.yaml'
    ovr.write_text(
        yaml.safe_dump({
            '/r550_base': {'ros__parameters': {'max_vx': 0.22, 'min_battery_voltage': 10.7}},
            '/r550_mission': {
                'ros__parameters': {
                    'target_laps': 4,
                    'direction': 'cw',
                    'lookahead_dist_m': 0.95,
                    'wall_margin_m': 0.18,
                    'visual_events_enabled': True,
                }
            },
            '/controller_server': {'ros__parameters': {'FollowPath.desired_linear_vel': 0.24}},
        }),
        encoding='utf-8',
    )
    assert resolve_overrides_file('', env={'R550_VAR_DIR': str(var_dir)}) == str(ovr)

    # Explicit non-existent path -> FileNotFoundError
    with pytest.raises(FileNotFoundError):
        resolve_overrides_file(str(tmp_path / 'does_not_exist.yaml'), env={'R550_VAR_DIR': str(var_dir)})

    node_map = load_node_overrides(str(ovr))
    assert node_map['r550_base']['max_vx'] == pytest.approx(0.22)
    assert node_map['r550_mission']['target_laps'] == 4
    assert node_map['controller_server']['FollowPath.desired_linear_vel'] == pytest.approx(0.24)

    mission_args = apply_node_arg_overrides(
        {'use_sim_time': 'false', 'target_laps': '2', 'direction': 'auto'},
        node_map.get('r550_mission', {}),
        {
            'target_laps': 'target_laps',
            'direction': 'direction',
            'lookahead_dist_m': 'lookahead_dist_m',
            'wall_margin_m': 'wall_margin_m',
            'visual_events_enabled': 'visual_events_enabled',
        },
    )
    assert mission_args['target_laps'] == '4'
    assert mission_args['direction'] == 'cw'
    assert mission_args['lookahead_dist_m'] == '0.95'
    assert mission_args['wall_margin_m'] == '0.18'
    assert mission_args['visual_events_enabled'] == 'true'


def _load_launch_module(filename: str):
    path = LAUNCH_DIR / filename
    assert path.is_file(), f'Missing launch file: {path}'
    spec = importlib.util.spec_from_file_location(filename.replace('.', '_'), path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _expand_launch_actions(
    launch_filename: str,
    overrides: dict[str, str] | None = None,
    *,
    argv: list[str] | None = None,
) -> list:
    mod = _load_launch_module(launch_filename)
    ld = mod.generate_launch_description()
    ctx = LaunchContext(argv=argv or [])
    for entity in ld.entities:
        if isinstance(entity, DeclareLaunchArgument):
            val = (
                overrides[entity.name]
                if overrides and entity.name in overrides
                else perform_substitutions(ctx, entity.default_value)
            )
            ctx.launch_configurations[entity.name] = val

    actions: list = []
    for entity in ld.entities:
        if isinstance(entity, OpaqueFunction):
            res = entity.execute(ctx)
            if res:
                actions.extend(res)
        elif not isinstance(entity, DeclareLaunchArgument):
            actions.append(entity)
    return actions


def _extract_includes_and_nodes(actions: list, ctx: LaunchContext):
    includes: dict[str, dict[str, str]] = {}
    nodes: list[Node] = []
    for act in actions:
        if isinstance(act, IncludeLaunchDescription):
            act.launch_description_source.get_launch_description(ctx)
            loc = act.launch_description_source.location
            args = {
                perform_substitutions(ctx, normalize_to_list_of_substitutions(k)):
                    perform_substitutions(ctx, normalize_to_list_of_substitutions(v))
                for k, v in act.launch_arguments
            }
            includes[pathlib.Path(loc).name] = args
        elif isinstance(act, Node):
            nodes.append(act)
    return includes, nodes


def _make_fake_pkg(root: pathlib.Path, pkg_name: str, launch_rel: str) -> pathlib.Path:
    prefix = root / pkg_name
    pkg_idx = prefix / 'share' / 'ament_index' / 'resource_index' / 'packages'
    pkg_idx.mkdir(parents=True)
    (pkg_idx / pkg_name).write_text('', encoding='utf-8')
    launch_file = prefix / 'share' / pkg_name / launch_rel
    launch_file.parent.mkdir(parents=True, exist_ok=True)
    launch_file.write_text(
        'from launch import LaunchDescription\n'
        'def generate_launch_description():\n'
        '    return LaunchDescription([])\n',
        encoding='utf-8',
    )
    return prefix


def test_real_stack_show_args_and_missing_sim_isolation(
    tmp_path: pathlib.Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """real_stack.launch.py loads cleanly when r550_sim is absent from AMENT_PREFIX_PATH."""
    filtered_ament = ':'.join(
        p for p in os.environ.get('AMENT_PREFIX_PATH', '').split(':')
        if p and pathlib.Path(p).name != 'r550_sim'
    )
    fake_vlm = _make_fake_pkg(tmp_path, 'r550_vlm', 'launch/vlm.launch.py')
    env_no_sim = dict(os.environ)
    env_no_sim['AMENT_PREFIX_PATH'] = f'{fake_vlm}:{filtered_ament}'

    proc = subprocess.run(
        ['ros2', 'launch', 'r550_bringup', 'real_stack.launch.py', '--show-args'],
        env=env_no_sim,
        capture_output=True,
        text=True,
        timeout=15,
    )
    assert proc.returncode == 0, proc.stderr
    for expected_arg in (
        'overrides_file',
        'enable_commands',
        'launch_camera',
        'launch_hsv',
        'launch_vlm',
        'vlm_paused',
        'launch_web',
    ):
        assert expected_arg in proc.stdout

    monkeypatch.setenv('AMENT_PREFIX_PATH', env_no_sim['AMENT_PREFIX_PATH'])
    monkeypatch.setenv('R550_VAR_DIR', str(tmp_path / 'empty_var'))
    with pytest.raises(PackageNotFoundError):
        get_package_share_directory('r550_sim')

    actions = _expand_launch_actions('real_stack.launch.py')
    ctx = LaunchContext()
    includes, nodes = _extract_includes_and_nodes(actions, ctx)

    assert 'sim.launch.py' not in includes
    assert 'description.launch.py' in includes
    assert includes['base.launch.py']['publish_tf'] == 'false'
    assert includes['base.launch.py']['enable_commands'] == 'false'
    assert includes['base.launch.py']['sim_mode'] == 'false'
    assert 'lidar.launch.py' in includes
    assert includes['navigation.launch.py']['use_sim_time'] == 'false'
    assert includes['mission.launch.py']['use_sim_time'] == 'false'
    assert includes['hsv.launch.py']['use_sim_time'] == 'false'
    assert includes['hsv.launch.py']['overrides_file'] == ''
    assert includes['vlm.launch.py']['paused'] == 'true'
    assert includes['vlm.launch.py']['use_sim_time'] == 'false'
    assert 'web.launch.py' not in includes

    usb_nodes = [n for n in nodes if n.node_package == 'usb_cam']
    assert len(usb_nodes) == 1
    assert usb_nodes[0].node_executable == 'usb_cam_node_exe'

    real_src = (LAUNCH_DIR / 'real_stack.launch.py').read_text(encoding='utf-8')
    assert 'r550_sim' not in real_src
    assert "('image_raw/compressed', '/camera/image/compressed')" in real_src
    assert "('camera_info', '/camera/camera_info')" in real_src

    # launch_camera:=false skips usb_cam; launch_web:=true includes web.launch.py when present
    fake_web = _make_fake_pkg(tmp_path, 'r550_web', 'launch/web.launch.py')
    monkeypatch.setenv('AMENT_PREFIX_PATH', f'{fake_web}:{env_no_sim["AMENT_PREFIX_PATH"]}')
    actions_custom = _expand_launch_actions(
        'real_stack.launch.py',
        {'launch_camera': 'false', 'launch_web': 'true', 'launch_vlm': 'false', 'launch_hsv': 'false'},
    )
    includes_custom, nodes_custom = _extract_includes_and_nodes(actions_custom, ctx)
    assert [n for n in nodes_custom if n.node_package == 'usb_cam'] == []
    assert 'vlm.launch.py' not in includes_custom
    assert 'hsv.launch.py' not in includes_custom
    assert 'web.launch.py' in includes_custom


def test_real_stack_enable_commands_override_and_cli_precedence(
    tmp_path: pathlib.Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """overrides.yaml applies enable_commands unless the CLI explicitly forces the arg."""
    var_cfg = tmp_path / 'var' / 'config'
    var_cfg.mkdir(parents=True)
    ovr = var_cfg / 'overrides.yaml'
    ovr.write_text(
        yaml.safe_dump({
            '/r550_base': {'ros__parameters': {'enable_commands': True}},
        }),
        encoding='utf-8',
    )
    monkeypatch.setenv('R550_VAR_DIR', str(tmp_path / 'var'))

    actions = _expand_launch_actions('real_stack.launch.py')
    ctx = LaunchContext()
    includes, _ = _extract_includes_and_nodes(actions, ctx)
    assert includes['base.launch.py']['enable_commands'] == 'true'

    # Explicit command-line override is never replaced by the persisted value.
    actions_cli = _expand_launch_actions(
        'real_stack.launch.py',
        {'enable_commands': 'false'},
        argv=['enable_commands:=false'],
    )
    includes_cli, _ = _extract_includes_and_nodes(actions_cli, ctx)
    assert includes_cli['base.launch.py']['enable_commands'] == 'false'

    # No override file and no CLI override -> strict safe default.
    ovr.unlink()
    actions_default = _expand_launch_actions('real_stack.launch.py')
    includes_default, _ = _extract_includes_and_nodes(actions_default, ctx)
    assert includes_default['base.launch.py']['enable_commands'] == 'false'


def test_sim_stack_show_args_overrides_and_vlm_paused_default(
    tmp_path: pathlib.Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """sim_stack.launch.py exposes args, loads overrides.yaml, and defaults VLM paused:=true."""
    proc = subprocess.run(
        ['ros2', 'launch', 'r550_bringup', 'sim_stack.launch.py', '--show-args'],
        capture_output=True,
        text=True,
        timeout=15,
    )
    assert proc.returncode == 0, proc.stderr
    for expected_arg in (
        'headless',
        'world',
        'x',
        'y',
        'yaw',
        'overrides_file',
        'launch_hsv',
        'launch_vlm',
        'vlm_paused',
        'launch_web',
    ):
        assert expected_arg in proc.stdout

    fake_vlm = _make_fake_pkg(tmp_path, 'r550_vlm', 'launch/vlm.launch.py')
    base_ament = ':'.join(
        p for p in os.environ.get('AMENT_PREFIX_PATH', '').split(':')
        if p and pathlib.Path(p).name != 'r550_vlm'
    )
    monkeypatch.setenv('AMENT_PREFIX_PATH', f'{fake_vlm}:{base_ament}')

    var_cfg = tmp_path / 'var' / 'config'
    var_cfg.mkdir(parents=True)
    ovr = var_cfg / 'overrides.yaml'
    ovr.write_text(
        yaml.safe_dump({
            '/r550_mission': {
                'ros__parameters': {
                    'target_laps': 5,
                    'direction': 'ccw',
                    'lookahead_dist_m': 1.05,
                    'wall_margin_m': 0.17,
                    'visual_events_enabled': True,
                }
            },
            '/controller_server': {
                'ros__parameters': {'FollowPath.desired_linear_vel': 0.25}
            },
        }),
        encoding='utf-8',
    )
    monkeypatch.setenv('R550_VAR_DIR', str(tmp_path / 'var'))

    actions = _expand_launch_actions('sim_stack.launch.py')
    ctx = LaunchContext()
    includes, _nodes = _extract_includes_and_nodes(actions, ctx)

    assert includes['sim.launch.py']['launch_safety_gate'] == 'true'
    assert includes['sim.launch.py']['publish_odom_tf'] == 'false'
    assert includes['sim.launch.py']['headless'] == 'true'
    assert includes['sim.launch.py']['world'] == 'track'

    assert includes['navigation.launch.py']['use_sim_time'] == 'true'
    assert includes['navigation.launch.py']['overrides_file'] == str(ovr)

    assert includes['mission.launch.py']['use_sim_time'] == 'true'
    assert includes['mission.launch.py']['target_laps'] == '5'
    assert includes['mission.launch.py']['direction'] == 'ccw'
    assert includes['mission.launch.py']['lookahead_dist_m'] == '1.05'
    assert includes['mission.launch.py']['wall_margin_m'] == '0.17'
    assert includes['mission.launch.py']['visual_events_enabled'] == 'true'

    assert includes['vlm.launch.py']['use_sim_time'] == 'true'
    assert includes['vlm.launch.py']['paused'] == 'true'
    assert includes['hsv.launch.py']['use_sim_time'] == 'true'
    assert includes['hsv.launch.py']['overrides_file'] == str(ovr)

    # Explicit override vlm_paused:=false propagates
    actions_unpaused = _expand_launch_actions('sim_stack.launch.py', {'vlm_paused': 'false'})
    includes_unpaused, _ = _extract_includes_and_nodes(actions_unpaused, ctx)
    assert includes_unpaused['vlm.launch.py']['paused'] == 'false'

    # Explicit override launch_vlm:=false omits vlm.launch.py even when r550_vlm is installed
    actions_vlm_disabled = _expand_launch_actions('sim_stack.launch.py', {'launch_vlm': 'false'})
    includes_vlm_disabled, _ = _extract_includes_and_nodes(actions_vlm_disabled, ctx)
    assert 'sim.launch.py' in includes_vlm_disabled
    assert 'vlm.launch.py' not in includes_vlm_disabled

    # If r550_vlm is not installed yet, sim_stack still expands cleanly without raising
    monkeypatch.setenv('AMENT_PREFIX_PATH', base_ament)
    actions_no_vlm = _expand_launch_actions('sim_stack.launch.py')
    includes_no_vlm, _ = _extract_includes_and_nodes(actions_no_vlm, ctx)
    assert 'sim.launch.py' in includes_no_vlm
    assert 'vlm.launch.py' not in includes_no_vlm


