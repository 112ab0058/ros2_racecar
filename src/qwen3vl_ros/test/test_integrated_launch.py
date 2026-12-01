"""launch_testing integration tests for the unified qwen3vl.launch.py launch file."""

import io
import os
import tempfile
import threading
import unittest

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
import launch_testing
import launch_testing.actions
from PIL import Image as PilImage
import pytest
from qwen3vl_interfaces.msg import InferenceResult
import rclpy
from sensor_msgs.msg import CompressedImage
from test_support import FakeOpenAIServer, find_free_port, spin_until


@pytest.mark.launch_test
@launch_testing.parametrize('use_mock_camera', [None, 'false'])
def generate_test_description(use_mock_camera: str | None):
    """Launch qwen3vl.launch.py against a local fake OpenAI server."""
    fake_server = FakeOpenAIServer(response_text='Integrated launch test scene.')
    api_port = fake_server.start()
    gradio_port = find_free_port()

    params_fd, params_path = tempfile.mkstemp(prefix='qwen3vl_test_params_', suffix='.yaml')
    with os.fdopen(params_fd, 'w', encoding='utf-8') as f:
        f.write('/**:\n  ros__parameters:\n    interval: 0.4\n')

    launch_args = {
        'media_path': '',
        'framerate': '15.0',
        'image_width': '320',
        'image_height': '240',
        'frame_id': 'sim_camera',
        'image_topic': '/camera/image/compressed',
        'result_topic': '/qwen3vl/result',
        'api_base_url': f'http://127.0.0.1:{api_port}/v1',
        'model': 'qwen3-vl:2b-instruct-q8_0',
        'interval': '0.4',
        'prompt': 'Describe the simulated camera frame.',
        'language': 'English',
        'paused': 'false',
        'max_tokens': '64',
        'timeout': '5.0',
        'max_image_size': '640',
        'jpeg_quality': '85',
        'history_size': '10',
        'gradio_port': str(gradio_port),
        'params_file': params_path,
    }
    if use_mock_camera is not None:
        launch_args['use_mock_camera'] = use_mock_camera

    integrated_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('qwen3vl_ros'),
                'launch',
                'qwen3vl.launch.py',
            ])
        ),
        launch_arguments=launch_args.items(),
    )

    return (
        LaunchDescription([
            integrated_launch,
            launch_testing.actions.ReadyToTest(),
        ]),
        {
            'fake_server': fake_server,
            'use_mock_camera': use_mock_camera,
            'params_path': params_path,
        },
    )


class TestIntegratedLaunch(unittest.TestCase):
    """Verify qwen3vl.launch.py behavior with and without mock_camera."""

    @classmethod
    def setUpClass(cls) -> None:
        if not rclpy.ok():
            rclpy.init()

    @classmethod
    def tearDownClass(cls) -> None:
        if rclpy.ok():
            rclpy.shutdown()

    def setUp(self) -> None:
        self.node = rclpy.create_node('test_integrated_launch_client')
        self._lock = threading.Lock()
        self.images: list[CompressedImage] = []
        self.results: list[InferenceResult] = []

        self.img_sub = self.node.create_subscription(
            CompressedImage, '/camera/image/compressed', self._on_image, 20
        )
        self.res_sub = self.node.create_subscription(
            InferenceResult, '/qwen3vl/result', self._on_result, 10
        )

    def tearDown(self) -> None:
        self.node.destroy_node()

    def _on_image(self, msg: CompressedImage) -> None:
        with self._lock:
            self.images.append(msg)

    def _on_result(self, msg: InferenceResult) -> None:
        with self._lock:
            self.results.append(msg)

    def _spin_until(self, predicate, timeout_sec: float = 8.0) -> bool:
        return spin_until(self.node, predicate, timeout_sec=timeout_sec)

    def _discovered_node_names(self) -> set[str]:
        return {name for name, _ns in self.node.get_node_names_and_namespaces()}

    def _assert_result_fields(
        self,
        res: InferenceResult,
        fake_server: FakeOpenAIServer,
        expected_frame_id: str,
    ) -> None:
        self.assertEqual(res.header.frame_id, expected_frame_id)
        self.assertEqual(res.prompt, 'Describe the simulated camera frame.')
        self.assertEqual(res.language, 'English')
        self.assertEqual(res.model, 'qwen3-vl:2b-instruct-q8_0')
        self.assertEqual(res.text, 'Integrated launch test scene.')
        self.assertGreater(res.latency, 0.0)
        self.assertEqual(res.image.format, 'jpeg')
        self.assertGreater(len(res.image.data), 0)
        with PilImage.open(io.BytesIO(bytes(res.image.data))) as decoded:
            self.assertEqual(decoded.format, 'JPEG')
        self.assertEqual(
            fake_server.requests[0]['messages'][0]['content'],
            'Always respond in English.',
        )

    def test_integrated_launch_pipeline(
        self,
        fake_server: FakeOpenAIServer,
        use_mock_camera: str | None,
    ) -> None:
        """Verify node presence, compressed camera topics, and /qwen3vl/result emissions."""
        expect_mock = use_mock_camera != 'false'
        if expect_mock:
            ready = self._spin_until(
                lambda: (
                    {'mock_camera', 'vlm_node'}.issubset(self._discovered_node_names())
                    and len(self.images) >= 1
                    and len(self.results) >= 1
                ),
                timeout_sec=10.0,
            )
            self.assertTrue(
                ready,
                f'Timed out waiting for mock_camera + vlm_node; '
                f'nodes={self._discovered_node_names()}, '
                f'imgs={len(self.images)}, results={len(self.results)}',
            )
            with self._lock:
                img = self.images[0]
                res = self.results[0]

            self.assertEqual(img.format, 'jpeg')
            self.assertEqual(img.header.frame_id, 'sim_camera')
            with PilImage.open(io.BytesIO(bytes(img.data))) as decoded:
                self.assertEqual(decoded.format, 'JPEG')
                self.assertEqual(decoded.size, (320, 240))
            self.assertEqual(self.node.count_publishers('/camera_info'), 0)
            self.assertEqual(self.node.count_publishers('/image_raw'), 0)
            self.assertGreater(self.node.count_subscribers('/camera/image/compressed'), 0)
            self.assertTrue(res.header.stamp.sec > 0 or res.header.stamp.nanosec > 0)
            self._assert_result_fields(res, fake_server, expected_frame_id='sim_camera')
            return

        # use_mock_camera == 'false': only vlm_node starts; mock_camera must be absent.
        vlm_ready = self._spin_until(
            lambda: (
                'vlm_node' in self._discovered_node_names()
                and self.node.count_publishers('/qwen3vl/result') > 0
                and self.node.count_subscribers('/camera/image/compressed') > 0
            ),
            timeout_sec=10.0,
        )
        self.assertTrue(
            vlm_ready,
            f'Timed out waiting for vlm_node; nodes={self._discovered_node_names()}',
        )

        # Wait briefly to confirm no mock_camera node or frames appear autonomously.
        self._spin_until(lambda: False, timeout_sec=0.6)
        self.assertNotIn('mock_camera', self._discovered_node_names())
        self.assertEqual(self.node.count_publishers('/camera_info'), 0)
        self.assertEqual(self.node.count_publishers('/image_raw'), 0)
        self.assertGreater(self.node.count_subscribers('/camera/image/compressed'), 0)
        self.assertEqual(len(self.images), 0)
        self.assertEqual(len(self.results), 0)

        ext_pub = self.node.create_publisher(
            CompressedImage, '/camera/image/compressed', 10
        )
        try:
            self.assertTrue(
                self._spin_until(lambda: ext_pub.get_subscription_count() > 0, timeout_sec=5.0),
                'Timed out waiting for vlm_node subscription on /camera/image/compressed',
            )
            buf = io.BytesIO()
            PilImage.new('RGB', (160, 120), color=(64, 64, 64)).save(
                buf, format='JPEG', quality=85
            )
            ext_msg = CompressedImage()
            ext_msg.header.stamp.sec = 777
            ext_msg.header.stamp.nanosec = 123456789
            ext_msg.header.frame_id = 'external_wall_node'
            ext_msg.format = 'jpeg'
            ext_msg.data = buf.getvalue()
            ext_pub.publish(ext_msg)

            self.assertTrue(
                self._spin_until(lambda: len(self.results) >= 1, timeout_sec=6.0),
                'Timed out waiting for /qwen3vl/result from external CompressedImage frame',
            )
            with self._lock:
                res = self.results[0]

            self.assertEqual(res.header.stamp.sec, 777)
            self.assertEqual(res.header.stamp.nanosec, 123456789)
            self._assert_result_fields(res, fake_server, expected_frame_id='external_wall_node')
        finally:
            self.node.destroy_publisher(ext_pub)


@launch_testing.post_shutdown_test()
class TestShutdown:
    """Verify clean shutdown and test resource cleanup."""

    def test_exit_code(
        self,
        proc_info,
        fake_server: FakeOpenAIServer,
        params_path: str,
    ) -> None:
        fake_server.stop()
        if os.path.exists(params_path):
            os.unlink(params_path)
        launch_testing.asserts.assertExitCodes(proc_info)
