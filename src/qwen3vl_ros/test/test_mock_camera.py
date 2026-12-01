"""Integration and unit tests for the CompressedImage mock_camera node."""

import io
import os
import shutil
import tempfile
import threading
import unittest

import cv2
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import launch_testing
import launch_testing.actions
import numpy as np
from PIL import Image as PilImage
import pytest
from qwen3vl_ros.launch_common import MOCK_CAMERA_ARG_SPECS
from qwen3vl_ros.mock_camera_node import MockCameraNode
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import CompressedImage
from test_support import spin_until


@pytest.mark.launch_test
def generate_test_description():
    """Launch default, media-playback, and launch-file mock_camera nodes."""
    tmp_dir = tempfile.mkdtemp(prefix='mock_camera_test_')
    img_path = os.path.join(tmp_dir, 'sample.png')
    img_arr = np.full((120, 160, 3), (15, 190, 85), dtype=np.uint8)
    PilImage.fromarray(img_arr, mode='RGB').save(img_path)

    vid_path = os.path.join(tmp_dir, 'sample.avi')
    writer = cv2.VideoWriter(
        vid_path, cv2.VideoWriter_fourcc(*'MJPG'), 10.0, (160, 120)
    )
    assert writer.isOpened(), 'Failed to create test video file'
    # BGR colors for VideoWriter -> RGB: Red, Green, Blue
    for bgr_color in [(20, 20, 220), (20, 220, 20), (220, 20, 20)]:
        writer.write(np.full((120, 160, 3), bgr_color, dtype=np.uint8))
    writer.release()

    mock_camera_default = Node(
        package='qwen3vl_ros',
        executable='mock_camera',
        name='mock_camera_default',
        output='screen',
    )

    mock_camera_image = Node(
        package='qwen3vl_ros',
        executable='mock_camera',
        name='mock_camera_image',
        output='screen',
        parameters=[
            {
                'media_path': img_path,
                'image_topic': '/test_image/image/compressed',
                'image_width': 160,
                'image_height': 120,
                'framerate': 25.0,
                'frame_id': 'img_cam',
            }
        ],
    )

    mock_camera_video = Node(
        package='qwen3vl_ros',
        executable='mock_camera',
        name='mock_camera_video',
        output='screen',
        parameters=[
            {
                'media_path': vid_path,
                'image_topic': '/test_video/image/compressed',
                'image_width': 160,
                'image_height': 120,
                'framerate': 25.0,
                'frame_id': 'vid_cam',
            }
        ],
    )

    mock_camera_launched = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('qwen3vl_ros'),
                'launch',
                'mock_camera.launch.py',
            ])
        ),
        launch_arguments={
            'media_path': '',
            'framerate': '15.0',
            'image_width': '320',
            'image_height': '240',
            'frame_id': 'launched_cam',
            'image_topic': '/launched/image/compressed',
            'jpeg_quality': '75',
        }.items(),
    )

    return (
        LaunchDescription([
            mock_camera_default,
            mock_camera_image,
            mock_camera_video,
            mock_camera_launched,
            launch_testing.actions.ReadyToTest(),
        ]),
        {
            'tmp_dir': tmp_dir,
        },
    )


def _decode_jpeg_rgb(msg: CompressedImage) -> np.ndarray:
    """Decode a JPEG CompressedImage payload into an RGB uint8 numpy array."""
    with PilImage.open(io.BytesIO(bytes(msg.data))) as pil_img:
        return np.asarray(pil_img.convert('RGB'), dtype=np.uint8)


class TestMockCamera(unittest.TestCase):
    """Verify mock_camera outputs CompressedImage frames and validates parameters."""

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()

    @classmethod
    def tearDownClass(cls) -> None:
        rclpy.shutdown()

    def setUp(self) -> None:
        self.node = rclpy.create_node('test_mock_camera_client')
        self._lock = threading.Lock()
        self.images: list[CompressedImage] = []

        self.img_sub = self.node.create_subscription(
            CompressedImage, '/camera/image/compressed', self._on_image, 20
        )

    def tearDown(self) -> None:
        self.node.destroy_node()

    def _on_image(self, msg: CompressedImage) -> None:
        with self._lock:
            self.images.append(msg)

    def _spin_until(self, predicate, timeout_sec: float = 5.0) -> bool:
        return spin_until(self.node, predicate, timeout_sec=timeout_sec)

    def test_01_default_topic_schema_and_synthetic_frames(self) -> None:
        """Verify CompressedImage defaults, no legacy topics, stamps, and changing frames."""
        ready = self._spin_until(
            lambda: len(self.images) >= 4,
            timeout_sec=5.0,
        )
        self.assertTrue(ready, 'Timed out waiting for /camera/image/compressed messages')

        self.assertEqual(
            self.node.get_publishers_info_by_topic('/camera_info'),
            [],
            'Expected zero publishers on /camera_info',
        )
        self.assertEqual(
            self.node.get_publishers_info_by_topic('/image_raw'),
            [],
            'Expected zero publishers on /image_raw',
        )

        with self._lock:
            images = list(self.images)

        first = images[0]
        self.assertEqual(first.format, 'jpeg')
        self.assertEqual(first.header.frame_id, 'camera')
        arr = _decode_jpeg_rgb(first)
        self.assertEqual((arr.shape[1], arr.shape[0]), (640, 480))

        stamps_ns = [
            msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            for msg in images
        ]
        self.assertTrue(all(ns > 0 for ns in stamps_ns), 'Expected non-zero timestamps')
        for prev_ns, curr_ns in zip(stamps_ns, stamps_ns[1:]):
            self.assertGreater(curr_ns, prev_ns, 'Timestamps must be monotonically increasing')

        # Synthetic frames include live timestamp & incrementing counter so JPEG bytes differ.
        self.assertNotEqual(bytes(images[0].data), bytes(images[1].data))
        self.assertNotEqual(bytes(images[1].data), bytes(images[2].data))

    def test_02_static_image_media_looping(self) -> None:
        """Verify media_path image playback loops continuously with matching pixels."""
        img_msgs: list[CompressedImage] = []
        sub_img = self.node.create_subscription(
            CompressedImage, '/test_image/image/compressed', img_msgs.append, 20
        )
        try:
            ready = self._spin_until(
                lambda: len(img_msgs) >= 4,
                timeout_sec=5.0,
            )
            self.assertTrue(ready, 'Timed out waiting for static image playback messages')

            for msg in img_msgs[:4]:
                self.assertEqual(msg.format, 'jpeg')
                self.assertEqual(msg.header.frame_id, 'img_cam')
                arr = _decode_jpeg_rgb(msg)
                self.assertEqual((arr.shape[1], arr.shape[0]), (160, 120))
                center = [int(v) for v in arr[60, 80]]
                for actual, expected in zip(center, [15, 190, 85]):
                    self.assertLessEqual(
                        abs(actual - expected),
                        10,
                        f'Pixel {center} differed from [15, 190, 85] beyond JPEG tolerance',
                    )

            stamps = [
                m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
                for m in img_msgs[:4]
            ]
            for prev_ns, curr_ns in zip(stamps, stamps[1:]):
                self.assertGreater(curr_ns, prev_ns)
        finally:
            self.node.destroy_subscription(sub_img)

    def test_03_video_media_looping(self) -> None:
        """Verify media_path video playback loops continuously past EOF."""
        img_msgs: list[CompressedImage] = []
        sub_img = self.node.create_subscription(
            CompressedImage, '/test_video/image/compressed', img_msgs.append, 30
        )
        try:
            ready = self._spin_until(
                lambda: len(img_msgs) >= 7,
                timeout_sec=5.0,
            )
            self.assertTrue(ready, 'Timed out waiting for looped video frames')

            channels: list[str] = []
            for msg in img_msgs[:7]:
                self.assertEqual(msg.format, 'jpeg')
                self.assertEqual(msg.header.frame_id, 'vid_cam')
                arr = _decode_jpeg_rgb(msg)
                self.assertEqual((arr.shape[1], arr.shape[0]), (160, 120))
                r, g, b = [int(v) for v in arr[60, 80]]
                idx = int(np.argmax([r, g, b]))
                channels.append(['R', 'G', 'B'][idx])

            # 3-frame video (R -> G -> B) must wrap seamlessly across >= 7 frames.
            expected_next = {'R': 'G', 'G': 'B', 'B': 'R'}
            for curr_ch, next_ch in zip(channels, channels[1:]):
                self.assertEqual(next_ch, expected_next[curr_ch], f'Bad sequence: {channels}')
            self.assertGreaterEqual(channels.count('R'), 2)
            self.assertGreaterEqual(channels.count('G'), 2)
            self.assertGreaterEqual(channels.count('B'), 2)
        finally:
            self.node.destroy_subscription(sub_img)

    def test_04_launch_file_arguments(self) -> None:
        """Verify mock_camera.launch.py applies custom launch arguments and arg specs."""
        arg_names = {spec.name for spec in MOCK_CAMERA_ARG_SPECS}
        self.assertIn('jpeg_quality', arg_names)
        self.assertNotIn('camera_info_topic', arg_names)
        self.assertNotIn('encoding', arg_names)

        img_msgs: list[CompressedImage] = []
        sub_img = self.node.create_subscription(
            CompressedImage, '/launched/image/compressed', img_msgs.append, 20
        )
        try:
            ready = self._spin_until(
                lambda: len(img_msgs) >= 3,
                timeout_sec=5.0,
            )
            self.assertTrue(ready, 'Timed out waiting for launched mock_camera messages')

            msg = img_msgs[0]
            self.assertEqual(msg.format, 'jpeg')
            self.assertEqual(msg.header.frame_id, 'launched_cam')
            arr = _decode_jpeg_rgb(msg)
            self.assertEqual((arr.shape[1], arr.shape[0]), (320, 240))
            self.assertNotEqual(bytes(img_msgs[0].data), bytes(img_msgs[1].data))
        finally:
            self.node.destroy_subscription(sub_img)

    def test_05_invalid_parameters_raise_value_error(self) -> None:
        """Verify MockCameraNode rejects invalid framerate, dimensions, and jpeg_quality."""
        invalid_overrides = [
            ('framerate', 0.0),
            ('framerate', -5.0),
            ('framerate', float('nan')),
            ('framerate', float('inf')),
            ('framerate', True),
            ('image_width', 0),
            ('image_width', -10),
            ('image_width', False),
            ('image_height', 0),
            ('image_height', -10),
            ('image_height', True),
            ('jpeg_quality', 0),
            ('jpeg_quality', -1),
            ('jpeg_quality', 101),
            ('jpeg_quality', True),
            ('jpeg_quality', False),
        ]
        for name, value in invalid_overrides:
            with self.subTest(param=name, value=value):
                with self.assertRaises(ValueError):
                    MockCameraNode(
                        parameter_overrides=[Parameter(name, value=value)]
                    )

    def test_06_jpeg_quality_bounds_and_compression_effect(self) -> None:
        """Verify valid jpeg_quality boundaries (1 and 100) and size effect."""
        low_node = MockCameraNode(
            parameter_overrides=[Parameter('jpeg_quality', value=1)]
        )
        high_node = MockCameraNode(
            parameter_overrides=[Parameter('jpeg_quality', value=100)]
        )
        try:
            rgb = low_node._render_synthetic_frame(1_000_000_000)
            low_buf = io.BytesIO()
            high_buf = io.BytesIO()
            PilImage.fromarray(rgb, mode='RGB').save(
                low_buf, format='JPEG', quality=low_node._jpeg_quality
            )
            PilImage.fromarray(rgb, mode='RGB').save(
                high_buf, format='JPEG', quality=high_node._jpeg_quality
            )
            self.assertLess(len(low_buf.getvalue()), len(high_buf.getvalue()))
        finally:
            low_node.shutdown()
            low_node.destroy_node()
            high_node.shutdown()
            high_node.destroy_node()


@launch_testing.post_shutdown_test()
class TestShutdown:
    """Verify mock_camera exits cleanly."""

    def test_exit_code(self, proc_info, tmp_dir: str) -> None:
        shutil.rmtree(tmp_dir, ignore_errors=True)
        launch_testing.asserts.assertExitCodes(proc_info)
