"""launch_testing tests verifying custom params_file values are not clobbered by defaults."""

import io
import os
import tempfile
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
from rcl_interfaces.srv import GetParameters
import rclpy
from sensor_msgs.msg import CompressedImage
from test_support import FakeOpenAIServer, find_free_port, spin_until


@pytest.mark.launch_test
def generate_test_description():
    """Launch qwen3vl.launch.py with a custom params_file and one explicit override."""
    fake_server = FakeOpenAIServer(response_text='YAML params ok.')
    api_port = fake_server.start()
    gradio_port = find_free_port()

    params_fd, params_path = tempfile.mkstemp(prefix='qwen3vl_custom_params_', suffix='.yaml')
    with os.fdopen(params_fd, 'w', encoding='utf-8') as f:
        f.write(
            '/**:\n'
            '  ros__parameters:\n'
            '    image_topic: "/custom/image_compressed"\n'
            '    result_topic: "/custom/result"\n'
            f'    api_base_url: "http://127.0.0.1:{api_port}/v1"\n'
            '    api_key: "yaml-secret-key"\n'
            '    model: "custom-yaml-model"\n'
            '    interval: 0.35\n'
            '    prompt: "Custom YAML prompt."\n'
            '    language: "Japanese"\n'
            '    paused: false\n'
            '    history_size: 12\n'
            '    max_tokens: 42\n'
            '    timeout: 7.5\n'
            '    max_image_size: 320\n'
            '    jpeg_quality: 72\n'
            f'    gradio_port: {gradio_port}\n'
        )

    launched = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('qwen3vl_ros'),
                'launch',
                'qwen3vl.launch.py',
            ])
        ),
        launch_arguments={
            'use_mock_camera': 'false',
            'params_file': params_path,
            'language': 'French',
        }.items(),
    )

    return (
        LaunchDescription([
            launched,
            launch_testing.actions.ReadyToTest(),
        ]),
        {
            'fake_server': fake_server,
            'params_path': params_path,
            'gradio_port': gradio_port,
        },
    )


class TestParamsFileNotClobbered(unittest.TestCase):
    """Verify custom params_file survives launch defaults while explicit args override."""

    @classmethod
    def setUpClass(cls) -> None:
        if not rclpy.ok():
            rclpy.init()

    @classmethod
    def tearDownClass(cls) -> None:
        if rclpy.ok():
            rclpy.shutdown()

    def setUp(self) -> None:
        self.node = rclpy.create_node('test_params_file_client')
        self.results: list[InferenceResult] = []
        self.pub = self.node.create_publisher(CompressedImage, '/custom/image_compressed', 10)
        self.sub = self.node.create_subscription(
            InferenceResult, '/custom/result', self.results.append, 10
        )
        self.get_cli = self.node.create_client(GetParameters, '/vlm_node/get_parameters')

    def tearDown(self) -> None:
        self.node.destroy_node()

    def _spin_until(self, predicate, timeout_sec: float = 8.0) -> bool:
        return spin_until(self.node, predicate, timeout_sec=timeout_sec)

    def test_custom_params_file_preserved_and_explicit_override_applied(
        self, fake_server: FakeOpenAIServer, gradio_port: int
    ) -> None:
        """Verify YAML values are intact and explicit launch override wins."""
        ready = self._spin_until(
            lambda: (
                self.pub.get_subscription_count() > 0
                and self.sub.get_publisher_count() > 0
                and self.get_cli.service_is_ready()
            ),
            timeout_sec=8.0,
        )
        self.assertTrue(ready, 'Timed out waiting for vlm_node on custom topics')

        names = [
            'image_topic',
            'result_topic',
            'api_key',
            'model',
            'interval',
            'prompt',
            'language',
            'paused',
            'history_size',
            'max_tokens',
            'timeout',
            'max_image_size',
            'jpeg_quality',
            'gradio_port',
        ]
        future = self.get_cli.call_async(GetParameters.Request(names=names))
        self.assertTrue(self._spin_until(future.done, timeout_sec=5.0))
        values = dict(zip(names, future.result().values))

        self.assertEqual(values['image_topic'].string_value, '/custom/image_compressed')
        self.assertEqual(values['result_topic'].string_value, '/custom/result')
        self.assertEqual(values['api_key'].string_value, 'yaml-secret-key')
        self.assertEqual(values['model'].string_value, 'custom-yaml-model')
        self.assertAlmostEqual(values['interval'].double_value, 0.35, places=3)
        self.assertEqual(values['prompt'].string_value, 'Custom YAML prompt.')
        self.assertEqual(values['language'].string_value, 'French')
        self.assertFalse(values['paused'].bool_value)
        self.assertEqual(values['history_size'].integer_value, 12)
        self.assertEqual(values['max_tokens'].integer_value, 42)
        self.assertAlmostEqual(values['timeout'].double_value, 7.5, places=3)
        self.assertEqual(values['max_image_size'].integer_value, 320)
        self.assertEqual(values['jpeg_quality'].integer_value, 72)
        self.assertEqual(values['gradio_port'].integer_value, gradio_port)

        pil_img = PilImage.new('RGB', (640, 480), color=(90, 90, 90))
        buf = io.BytesIO()
        pil_img.save(buf, format='JPEG', quality=90)
        msg = CompressedImage()
        msg.header.stamp.sec = 555
        msg.header.frame_id = 'custom_cam'
        msg.format = 'jpeg'
        msg.data = buf.getvalue()
        self.pub.publish(msg)

        self.assertTrue(self._spin_until(lambda: len(self.results) >= 1, timeout_sec=5.0))
        res = self.results[0]
        self.assertEqual(res.prompt, 'Custom YAML prompt.')
        self.assertEqual(res.language, 'French')
        self.assertEqual(res.model, 'custom-yaml-model')

        decoded = PilImage.open(io.BytesIO(bytes(res.image.data)))
        self.assertEqual(max(decoded.size), 320)

        req = fake_server.requests[-1]
        self.assertEqual(req['max_tokens'], 42)
        self.assertEqual(req['messages'][0]['content'], 'Always respond in French.')


@launch_testing.post_shutdown_test()
class TestShutdown:
    """Clean up temporary resources after launch test."""

    def test_exit_code(
        self, proc_info, fake_server: FakeOpenAIServer, params_path: str
    ) -> None:
        fake_server.stop()
        if os.path.exists(params_path):
            os.unlink(params_path)
        launch_testing.asserts.assertExitCodes(proc_info)
