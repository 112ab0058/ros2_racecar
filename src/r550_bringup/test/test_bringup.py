"""Tests for r550_bringup camera configs, overrides resolution, and launch stacks."""

from __future__ import annotations

import ast
import pathlib
import subprocess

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
