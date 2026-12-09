"""ROS 2 integration, schema discovery, and isolation tests for r550_hsv."""

from __future__ import annotations

import ast
import colorsys
import io
import math
import pathlib
import time

from ament_index_python.packages import (
    get_package_share_directory,
    get_resource,
    get_resources,
)
from PIL import Image as PilImage
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import CameraInfo, CompressedImage
import yaml

from r550_hsv.hsv_node import HsvNode, _default_parameter_spec
from r550_msgs.msg import ColorDetectionArray

PKG_ROOT = pathlib.Path(__file__).resolve().parent.parent


def _hsv_rgb(hue_deg: float, sat: float, val: float) -> tuple[int, int, int]:
    rgb = colorsys.hsv_to_rgb((hue_deg % 360.0) / 360.0, sat, val)
    return tuple(int(round(channel * 255.0)) for channel in rgb)


def _make_image_msg(
    width: int = 640,
    height: int = 360,
    *,
    box: tuple[int, int, int, int] = (60, 120, 140, 200),
    color: tuple[int, int, int] | None = None,
) -> CompressedImage:
    import numpy as np

    rgb = np.full((height, width, 3), 30, dtype=np.uint8)
    x0, y0, x1, y1 = box
    rgb[y0:y1, x0:x1] = np.asarray(color or _hsv_rgb(0.0, 1.0, 1.0), dtype=np.uint8)
    img = PilImage.fromarray(rgb, mode='RGB')
    buf = io.BytesIO()
    img.save(buf, format='JPEG', quality=95)

    msg = CompressedImage()
    msg.format = 'jpeg'
    msg.data = buf.getvalue()
    msg.header.frame_id = 'camera_optical_frame'
    return msg


def _make_camera_info(
    width: int = 640, height: int = 360, fx: float = 800.0, cx: float = 320.0
) -> CameraInfo:
    msg = CameraInfo()
    msg.width = width
    msg.height = height
    msg.k = [fx, 0.0, cx, 0.0, fx, height / 2.0, 0.0, 0.0, 1.0]
    return msg


def _spin_until(executor, predicate, timeout_sec: float = 5.0) -> bool:
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.05)
        if predicate():
            return True
    return False


def test_node_publishes_detections_and_debug_only_when_requested() -> None:
    rclpy.init()
    node = None
    helper = None
    executor = None
    try:
        node = HsvNode()
        helper = Node('r550_hsv_test_helper')
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.add_node(helper)

        image_pub = helper.create_publisher(CompressedImage, '/camera/image/compressed', 1)
        detections: list[ColorDetectionArray] = []
        debug_images: list[CompressedImage] = []
        helper.create_subscription(
            ColorDetectionArray, '/hsv/detections', detections.append, 10
        )

        assert _spin_until(executor, lambda: image_pub.get_subscription_count() >= 1)
        image_pub.publish(_make_image_msg())
        assert _spin_until(executor, lambda: len(detections) >= 1)

        # Debug preview stays off while publish_debug_image is false and nobody subscribes.
        for _ in range(5):
            executor.spin_once(timeout_sec=0.05)
        assert debug_images == []

        helper.create_subscription(
            CompressedImage, '/hsv/debug/compressed', debug_images.append, 10
        )
        assert _spin_until(executor, lambda: node._debug_pub.get_subscription_count() >= 1)
        image_pub.publish(_make_image_msg())
        assert _spin_until(executor, lambda: len(debug_images) >= 1)

        debug_msg = debug_images[-1]
        assert debug_msg.format == 'jpeg'
        assert bytes(debug_msg.data)[:2] == b'\xff\xd8'
        with PilImage.open(io.BytesIO(bytes(debug_msg.data))) as image:
            assert image.format == 'JPEG'
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        if helper is not None:
            helper.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def test_camera_info_updates_azimuth_and_publish_debug_parameter() -> None:
    rclpy.init()
    node = None
    helper = None
    executor = None
    try:
        node = HsvNode()
        helper = Node('r550_hsv_camera_info_helper')
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.add_node(helper)

        camera_info_pub = helper.create_publisher(CameraInfo, '/camera/camera_info', 10)
        image_pub = helper.create_publisher(CompressedImage, '/camera/image/compressed', 1)
        detections: list[ColorDetectionArray] = []
        debug_images: list[CompressedImage] = []
        helper.create_subscription(
            ColorDetectionArray, '/hsv/detections', detections.append, 10
        )
        helper.create_subscription(
            CompressedImage, '/hsv/debug/compressed', debug_images.append, 10
        )

        assert _spin_until(executor, lambda: camera_info_pub.get_subscription_count() >= 1)
        camera_info_pub.publish(_make_camera_info(fx=800.0, cx=320.0))
        assert _spin_until(executor, lambda: node._fx == 800.0 and node._cx == 320.0)

        result = node.set_parameters([Parameter('publish_debug_image', value=True)])
        assert result[0].successful

        assert _spin_until(executor, lambda: image_pub.get_subscription_count() >= 1)
        image_pub.publish(_make_image_msg(box=(60, 120, 140, 200)))
        assert _spin_until(executor, lambda: len(detections) >= 1 and len(debug_images) >= 1)

        reds = [det for det in detections[-1].detections if det.color == 'RED']
        assert len(reds) == 1
        det = reds[0]
        u_center = (det.x_min + det.x_max) / 2.0
        assert det.azimuth_rad == pytest.approx(-math.atan((u_center - 320.0) / 800.0))
        assert det.azimuth_rad > 0.0
        assert det.has_3d_point is False
        assert det.area > 0.0
        assert detections[-1].header.frame_id == 'camera_optical_frame'
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        if helper is not None:
            helper.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def test_ament_index_schema_declares_preview_topic_and_tunables() -> None:
    resources = get_resources('r550_settings_schema')
    assert 'r550_hsv' in resources

    content, _prefix = get_resource('r550_settings_schema', 'r550_hsv')
    schema_path = pathlib.Path(get_package_share_directory('r550_hsv')) / content.strip()
    raw = yaml.safe_load(schema_path.read_text(encoding='utf-8'))

    assert raw['group_id'] == 'hsv'
    assert raw['node'] == '/r550_hsv'
    assert raw['preview_image_topic'] == '/hsv/debug/compressed'

    names = {field['name'] for field in raw['fields']}
    assert {
        'publish_debug_image',
        'processing_width',
        'roi_y_min_ratio',
        'roi_y_max_ratio',
    } <= names
    assert {'red_hue_min', 'red_hue_max', 'red_hue2_min', 'red_hue2_max'} <= names
    assert {'green_hue_min', 'pink_hue_min', 'pink_min_area_px'} <= names

    declared = set(_default_parameter_spec())
    assert names <= declared

    spec = _default_parameter_spec()
    for field in raw['fields']:
        name = field['name']
        expected = spec[name][1]
        if isinstance(expected, float):
            assert float(field['default']) == pytest.approx(expected), name
        else:
            assert field['default'] == expected, name

    launch_path = (
        pathlib.Path(get_package_share_directory('r550_hsv')) / 'launch' / 'hsv.launch.py'
    )
    assert launch_path.is_file()


def test_packaged_yaml_defaults_match_detector_defaults() -> None:
    share = pathlib.Path(get_package_share_directory('r550_hsv'))
    raw = yaml.safe_load((share / 'config' / 'hsv_params.yaml').read_text(encoding='utf-8'))
    params = raw['r550_hsv']['ros__parameters']
    spec = _default_parameter_spec()
    assert set(params) == set(spec)
    for name, value in params.items():
        expected = spec[name][1]
        if isinstance(expected, float):
            assert float(value) == pytest.approx(expected), name
        else:
            assert value == expected, name


def test_parameter_validator_matches_console_schema_bounds() -> None:
    from r550_hsv.hsv_node import _param_error

    assert _param_error('processing_width', 79) is not None
    assert _param_error('processing_width', 80) is None
    assert _param_error('processing_width', 1281) is not None
    assert _param_error('jpeg_quality', 9) is not None
    assert _param_error('jpeg_quality', 10) is None
    assert _param_error('red_min_area_px', 0) is not None
    assert _param_error('red_min_area_px', 1) is None


def test_package_has_zero_cross_package_imports_and_no_cv_bridge() -> None:
    py_files = list((PKG_ROOT / 'r550_hsv').rglob('*.py')) + list(
        (PKG_ROOT / 'launch').glob('*.py')
    )
    assert py_files

    allowed_r550 = {'r550_hsv', 'r550_msgs'}
    forbidden = {'cv_bridge', 'gradio'}
    for py_path in py_files:
        text = py_path.read_text(encoding='utf-8')
        assert 'ground_truth' not in text, f'Forbidden ground_truth reference in {py_path}'
        tree = ast.parse(text, filename=str(py_path))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                names = [alias.name for alias in node.names]
            elif isinstance(node, ast.ImportFrom) and node.module:
                names = [node.module]
            else:
                continue
            for name in names:
                top = name.split('.')[0]
                assert top not in forbidden, f'Forbidden import {name} in {py_path}'
                if top.startswith('r550_'):
                    assert top in allowed_r550, f'Cross-package import {name} in {py_path}'
