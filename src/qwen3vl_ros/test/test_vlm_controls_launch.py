"""launch_testing integration tests for vlm_node ROS 2 parameter services and controls."""

import io
import unittest

from launch import LaunchDescription
from launch_ros.actions import Node
import launch_testing
import launch_testing.actions
from PIL import Image as PilImage
import pytest
from qwen3vl_interfaces.msg import InferenceResult
from rcl_interfaces.msg import Parameter as RosParameter
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
import rclpy
from sensor_msgs.msg import CompressedImage
from test_support import FakeOpenAIServer, find_free_port, spin_until


@pytest.mark.launch_test
def generate_test_description():
    fake_server = FakeOpenAIServer(response_text='Launch test scene.')
    api_port = fake_server.start()
    gradio_port = find_free_port()

    vlm_node = Node(
        package='qwen3vl_ros',
        executable='vlm_node',
        name='vlm_node',
        output='screen',
        parameters=[
            {
                'api_base_url': f'http://127.0.0.1:{api_port}/v1',
                'interval': 0.4,
                'timeout': 4.0,
                'gradio_port': gradio_port,
            }
        ],
    )

    return (
        LaunchDescription([
            vlm_node,
            launch_testing.actions.ReadyToTest(),
        ]),
        {
            'fake_server': fake_server,
        },
    )


class TestVlmControlsLaunch(unittest.TestCase):

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()

    @classmethod
    def tearDownClass(cls) -> None:
        rclpy.shutdown()

    def setUp(self) -> None:
        self.node = rclpy.create_node('test_vlm_param_client')
        self.results: list[InferenceResult] = []
        self.pub = self.node.create_publisher(CompressedImage, '/camera/image/compressed', 10)
        self.sub = self.node.create_subscription(
            InferenceResult,
            '/qwen3vl/result',
            self.results.append,
            10,
        )
        self.set_cli = self.node.create_client(SetParameters, '/vlm_node/set_parameters')
        self.get_cli = self.node.create_client(GetParameters, '/vlm_node/get_parameters')

        self.assertTrue(
            self._spin_until(
                lambda: (
                    self.pub.get_subscription_count() > 0
                    and self.sub.get_publisher_count() > 0
                    and self.set_cli.service_is_ready()
                    and self.get_cli.service_is_ready()
                ),
                timeout_sec=8.0,
            ),
            'Timed out waiting for vlm_node topics and parameter services',
        )

    def tearDown(self) -> None:
        self.node.destroy_node()

    def _spin_until(self, predicate, timeout_sec: float = 5.0) -> bool:
        return spin_until(self.node, predicate, timeout_sec=timeout_sec)

    def _make_image_msg(self, sec: int) -> CompressedImage:
        pil_img = PilImage.new('RGB', (160, 120), color=(100, 100, 100))
        buf = io.BytesIO()
        pil_img.save(buf, format='JPEG', quality=90)
        msg = CompressedImage()
        msg.header.stamp.sec = sec
        msg.header.stamp.nanosec = 0
        msg.header.frame_id = 'camera'
        msg.format = 'jpeg'
        msg.data = buf.getvalue()
        return msg

    def _set_param(self, name: str, ptype: int, **kwargs):
        val = ParameterValue(type=ptype, **kwargs)
        req = SetParameters.Request(parameters=[RosParameter(name=name, value=val)])
        future = self.set_cli.call_async(req)
        self.assertTrue(self._spin_until(future.done, timeout_sec=5.0))
        return future.result().results[0]

    def _get_param(self, name: str):
        req = GetParameters.Request(names=[name])
        future = self.get_cli.call_async(req)
        self.assertTrue(self._spin_until(future.done, timeout_sec=5.0))
        return future.result().values[0]

    def test_01_ros_param_validation_over_services(self) -> None:
        bad_interval = self._set_param(
            'interval', ParameterType.PARAMETER_DOUBLE, double_value=0.0
        )
        self.assertFalse(bad_interval.successful)
        self.assertAlmostEqual(
            self._get_param('interval').double_value,
            0.4,
            places=3,
        )

        bad_lang = self._set_param(
            'language', ParameterType.PARAMETER_STRING, string_value='Klingon'
        )
        self.assertFalse(bad_lang.successful)
        self.assertEqual(
            self._get_param('language').string_value,
            'Chinese - Traditional Chinese',
        )

    def test_02_pause_resume_and_forward_only_language_prompt_interval(
        self, fake_server: FakeOpenAIServer
    ) -> None:
        # Pause via ROS 2 SetParameters service -> silent /qwen3vl/result
        self.assertTrue(
            self._set_param('paused', ParameterType.PARAMETER_BOOL, bool_value=True).successful
        )
        self.results.clear()
        fake_server.reset()
        self.pub.publish(self._make_image_msg(sec=100))
        self._spin_until(lambda: False, timeout_sec=1.0)
        self.assertEqual(len(self.results), 0)
        self.assertEqual(len(fake_server.requests), 0)
        self.assertEqual(len(fake_server.unload_requests), 0)

        # Resume and start a slow request so we can mutate prompt/language mid-flight
        fake_server.reset(delay_sec=0.8, response_text='Slow initial response.')
        self.assertTrue(
            self._set_param('paused', ParameterType.PARAMETER_BOOL, bool_value=False).successful
        )
        self.assertTrue(
            self._spin_until(lambda: fake_server.in_flight_started.is_set(), timeout_sec=3.0)
        )

        # Mutate interval, prompt, and language while slow request is in flight
        self.assertTrue(
            self._set_param(
                'interval', ParameterType.PARAMETER_DOUBLE, double_value=0.25
            ).successful
        )
        self.assertTrue(
            self._set_param(
                'prompt',
                ParameterType.PARAMETER_STRING,
                string_value='Name the primary color.',
            ).successful
        )
        self.assertTrue(
            self._set_param(
                'language',
                ParameterType.PARAMETER_STRING,
                string_value='Arabic - Levantine',
            ).successful
        )

        # In-flight request finishes with its pre-mutation values
        self.assertTrue(
            self._spin_until(
                lambda: any(r.header.stamp.sec == 100 for r in self.results),
                timeout_sec=4.0,
            )
        )
        first = next(r for r in self.results if r.header.stamp.sec == 100)
        self.assertEqual(first.language, 'Chinese - Traditional Chinese')
        self.assertEqual(
            fake_server.requests[0]['messages'][0]['content'],
            'Always respond in Traditional Chinese.',
        )

        # Subsequent request uses updated prompt & natural-English Arabic - Levantine
        fake_server.delay_sec = 0.0
        self.pub.publish(self._make_image_msg(sec=101))
        self.assertTrue(
            self._spin_until(
                lambda: any(
                    r.header.stamp.sec == 101 and r.language == 'Arabic - Levantine'
                    for r in self.results
                ),
                timeout_sec=4.0,
            )
        )
        latest_req = fake_server.requests[-1]
        self.assertEqual(
            latest_req['messages'][0]['content'],
            'Always respond in Levantine Arabic.',
        )
        self.assertEqual(
            latest_req['messages'][1]['content'][0]['text'],
            'Name the primary color.',
        )

        # Verify Chinese - Cantonese and Waray (Philippines) over wire
        for key, expected_sys in (
            ('Chinese - Cantonese', 'Always respond in Cantonese.'),
            ('Waray (Philippines)', 'Always respond in Waray (Philippines).'),
        ):
            self.assertTrue(
                self._set_param(
                    'language', ParameterType.PARAMETER_STRING, string_value=key
                ).successful
            )
            stamp_sec = 102 if key == 'Chinese - Cantonese' else 103
            self.pub.publish(self._make_image_msg(sec=stamp_sec))
            self.assertTrue(
                self._spin_until(
                    lambda k=key, s=stamp_sec: any(
                        r.header.stamp.sec == s and r.language == k for r in self.results
                    ),
                    timeout_sec=4.0,
                )
            )
            self.assertEqual(
                fake_server.requests[-1]['messages'][0]['content'],
                expected_sys,
            )


@launch_testing.post_shutdown_test()
class TestShutdown:
    def test_exit_code(self, proc_info, fake_server: FakeOpenAIServer) -> None:
        fake_server.stop()
        launch_testing.asserts.assertExitCodes(proc_info)
