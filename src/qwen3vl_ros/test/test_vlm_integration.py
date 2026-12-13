import base64
import io
import threading
import time
import unittest
import urllib.request

from launch import LaunchDescription
from launch_ros.actions import Node
import launch_testing
import launch_testing.actions
from PIL import Image as PilImage
import pytest
from qwen3vl_interfaces.msg import InferenceResult
import rclpy
from sensor_msgs.msg import CompressedImage
from test_support import FakeOpenAIServer, find_free_port, spin_until


@pytest.mark.launch_test
def generate_test_description():
    fake_server = FakeOpenAIServer(response_text='A bright test scene with geometric shapes.')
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
                'model': 'qwen3-vl:2b-instruct-q8_0',
                'interval': 0.5,
                'timeout': 2.0,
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
            'gradio_port': gradio_port,
        },
    )


class TestVlmIntegration(unittest.TestCase):

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()

    @classmethod
    def tearDownClass(cls) -> None:
        rclpy.shutdown()

    def setUp(self) -> None:
        self.node = rclpy.create_node('test_vlm_client')
        self.results: list[InferenceResult] = []
        self.result_event = threading.Event()
        self.pub = self.node.create_publisher(CompressedImage, '/camera/image/compressed', 10)
        self.sub = self.node.create_subscription(
            InferenceResult,
            '/qwen3vl/result',
            self._on_result,
            10,
        )
        connected = self._spin_until(
            lambda: self.pub.get_subscription_count() > 0 and self.sub.get_publisher_count() > 0,
            timeout_sec=5.0,
        )
        self.assertTrue(connected, 'Timed out waiting for DDS discovery with vlm_node')

    def tearDown(self) -> None:
        self.node.destroy_node()

    def _on_result(self, msg: InferenceResult) -> None:
        self.results.append(msg)
        self.result_event.set()

    def _spin_until(self, predicate, timeout_sec: float = 5.0) -> bool:
        return spin_until(self.node, predicate, timeout_sec=timeout_sec)

    def _make_image_msg(
        self,
        width: int,
        height: int,
        sec: int,
        nanosec: int,
        frame_id: str = 'camera',
    ) -> CompressedImage:
        pil_img = PilImage.new('RGB', (width, height), color=(40, 120, 200))
        buf = io.BytesIO()
        pil_img.save(buf, format='JPEG', quality=90)
        msg = CompressedImage()
        msg.header.stamp.sec = sec
        msg.header.stamp.nanosec = nanosec
        msg.header.frame_id = frame_id
        msg.format = 'jpeg'
        msg.data = buf.getvalue()
        return msg

    def _wait_for_stamp(self, sec: int, timeout_sec: float = 5.0) -> InferenceResult | None:
        self._spin_until(
            lambda: any(r.header.stamp.sec == sec for r in self.results),
            timeout_sec=timeout_sec,
        )
        for res in self.results:
            if res.header.stamp.sec == sec:
                return res
        return None

    def test_00_silent_before_first_frame(self, fake_server: FakeOpenAIServer) -> None:
        fake_server.reset()
        self._spin_until(lambda: self.pub.get_subscription_count() > 0, timeout_sec=5.0)
        self.assertGreater(self.pub.get_subscription_count(), 0)

        # Wait across more than two 0.5s intervals without publishing any frame
        self._spin_until(lambda: False, timeout_sec=1.2)
        self.assertEqual(len(self.results), 0)
        self.assertEqual(len(fake_server.requests), 0)

    def test_01_end_to_end_inference_and_payload_contract(
        self, fake_server: FakeOpenAIServer
    ) -> None:
        fake_server.reset(response_text='這是一個測試場景。')
        self._spin_until(lambda: self.pub.get_subscription_count() > 0, timeout_sec=5.0)

        img_msg = self._make_image_msg(640, 480, sec=123, nanosec=456789000, frame_id='test_cam')
        self.pub.publish(img_msg)

        res = self._wait_for_stamp(123, timeout_sec=5.0)
        self.assertIsNotNone(res, 'Expected an InferenceResult on /qwen3vl/result')
        assert res is not None

        self.assertEqual(res.header.stamp.sec, 123)
        self.assertEqual(res.header.stamp.nanosec, 456789000)
        self.assertEqual(res.header.frame_id, 'test_cam')
        self.assertEqual(res.language, 'Chinese - Traditional Chinese')
        self.assertEqual(res.model, 'qwen3-vl:2b-instruct-q8_0')
        self.assertEqual(res.text, '這是一個測試場景。')
        self.assertGreater(res.latency, 0.0)
        self.assertIn('describe', res.prompt.lower())
        self.assertEqual(res.image.format, 'jpeg')
        self.assertEqual(res.image.header.stamp.sec, 123)
        self.assertEqual(res.image.header.stamp.nanosec, 456789000)

        # Verify outbound /v1/chat/completions payload matches exact preprocessed JPEG bytes
        self.assertGreaterEqual(len(fake_server.requests), 1)
        req = fake_server.requests[-1]
        self.assertEqual(req['model'], 'qwen3-vl:2b-instruct-q8_0')
        self.assertEqual(req['max_tokens'], 128)
        messages = req['messages']
        self.assertEqual(messages[0]['role'], 'system')
        self.assertEqual(messages[0]['content'], 'Always respond in Traditional Chinese.')
        self.assertEqual(messages[1]['role'], 'user')
        user_parts = messages[1]['content']
        text_parts = [p for p in user_parts if p.get('type') == 'text']
        image_parts = [p for p in user_parts if p.get('type') == 'image_url']
        self.assertEqual(len(text_parts), 1)
        self.assertEqual(text_parts[0]['text'], res.prompt)
        self.assertEqual(len(image_parts), 1)
        url = image_parts[0]['image_url']['url']
        self.assertTrue(url.startswith('data:image/jpeg;base64,'))
        sent_jpeg = base64.b64decode(url.split(',', 1)[1])
        self.assertEqual(bytes(res.image.data), sent_jpeg)

        decoded = PilImage.open(io.BytesIO(sent_jpeg))
        self.assertEqual(decoded.format, 'JPEG')
        self.assertEqual(decoded.size, (640, 480))

    def test_02_preprocessing_bounds_and_latest_frame_slot(
        self, fake_server: FakeOpenAIServer
    ) -> None:
        fake_server.reset(response_text='Resized scene.')
        self._spin_until(lambda: self.pub.get_subscription_count() > 0, timeout_sec=5.0)

        # Rapidly publish three frames; single latest-frame slot must keep only 203
        self.pub.publish(self._make_image_msg(640, 480, sec=201, nanosec=0))
        self.pub.publish(self._make_image_msg(640, 480, sec=202, nanosec=0))
        self.pub.publish(self._make_image_msg(1280, 960, sec=203, nanosec=0))

        got_203 = self._spin_until(
            lambda: any(r.header.stamp.sec >= 201 for r in self.results),
            timeout_sec=5.0,
        )
        self.assertTrue(got_203, 'Expected result for burst of frames')
        burst_results = [r for r in self.results if r.header.stamp.sec >= 201]
        self.assertEqual(burst_results[0].header.stamp.sec, 203)

        decoded_large = PilImage.open(io.BytesIO(bytes(burst_results[0].image.data)))
        self.assertEqual(decoded_large.size, (640, 480))

        # Small frame must not be upscaled
        self.pub.publish(self._make_image_msg(320, 240, sec=204, nanosec=0))
        res_small = self._wait_for_stamp(204, timeout_sec=5.0)
        self.assertIsNotNone(res_small, 'Expected result for small 320x240 frame')
        assert res_small is not None
        decoded_small = PilImage.open(io.BytesIO(bytes(res_small.image.data)))
        self.assertEqual(decoded_small.size, (320, 240))

    def test_03_skip_when_busy_no_queueing(self, fake_server: FakeOpenAIServer) -> None:
        # Ensure frame 301 is already in the node's single latest-frame slot
        self._spin_until(lambda: fake_server.active_requests == 0, timeout_sec=5.0)
        fake_server.reset(delay_sec=0.0, response_text='Warmup 301.')
        self.pub.publish(self._make_image_msg(640, 480, sec=301, nanosec=0))
        self.assertIsNotNone(self._wait_for_stamp(301, timeout_sec=5.0))

        # Now switch to slow server and wait for next slow request (guaranteed to be 301)
        self.results.clear()
        fake_server.reset(delay_sec=1.3, response_text='Slow response.')
        started = fake_server.in_flight_started.wait(timeout=3.0)
        self.assertTrue(started, 'Expected slow inference request to start')

        # Publish newer frame 302 while 301 is in flight across >1 timer tick (0.5s)
        self.pub.publish(self._make_image_msg(640, 480, sec=302, nanosec=0))
        self._spin_until(lambda: False, timeout_sec=0.8)
        self.assertEqual(fake_server.max_concurrent_requests, 1)
        self.assertEqual(len(fake_server.requests), 1)

        # Wait for slow 301 to complete and confirm no backlog burst happened
        res_301 = self._wait_for_stamp(301, timeout_sec=5.0)
        self.assertIsNotNone(res_301, 'Expected slow request 301 to complete')
        assert res_301 is not None
        self.assertEqual(res_301.text, 'Slow response.')
        self.assertEqual(fake_server.max_concurrent_requests, 1)

        # Restore fast server and confirm subsequent tick processes 302
        fake_server.delay_sec = 0.0
        res_302 = self._wait_for_stamp(302, timeout_sec=5.0)
        self.assertIsNotNone(res_302, 'Expected 302 to run on subsequent tick after 301')

    def test_04_error_timeout_silence_and_recovery(self, fake_server: FakeOpenAIServer) -> None:
        self._spin_until(lambda: fake_server.active_requests == 0, timeout_sec=5.0)

        # 0. Corrupted CompressedImage -> silent on /qwen3vl/result, no HTTP call
        fake_server.reset(status_code=200, delay_sec=0.0)
        bad_msg = CompressedImage()
        bad_msg.header.stamp.sec = 400
        bad_msg.header.frame_id = 'camera'
        bad_msg.format = 'jpeg'
        bad_msg.data = b'corrupted-jpeg-bytes'
        self.pub.publish(bad_msg)
        self._spin_until(lambda: False, timeout_sec=0.8)
        self.assertFalse(any(r.header.stamp.sec == 400 for r in self.results))
        self.assertEqual(len(fake_server.requests), 0)

        # 1. HTTP 500 error -> silent on /qwen3vl/result
        fake_server.reset(status_code=500, delay_sec=0.0)
        self.pub.publish(self._make_image_msg(640, 480, sec=401, nanosec=0))
        self.assertTrue(fake_server.request_received.wait(timeout=3.0))
        self._spin_until(lambda: False, timeout_sec=0.7)
        self.assertFalse(any(r.header.stamp.sec == 401 for r in self.results))

        # 2. Malformed JSON response -> silent on /qwen3vl/result
        fake_server.reset(status_code=200, malformed_body=True)
        self.pub.publish(self._make_image_msg(640, 480, sec=402, nanosec=0))
        self.assertTrue(fake_server.request_received.wait(timeout=3.0))
        self._spin_until(lambda: False, timeout_sec=0.7)
        self.assertFalse(any(r.header.stamp.sec == 402 for r in self.results))

        # 3. Client timeout (server sleeps 2.6s > node timeout 2.0s) -> silent
        fake_server.reset(status_code=200, delay_sec=2.6)
        self.pub.publish(self._make_image_msg(640, 480, sec=403, nanosec=0))
        self.assertTrue(fake_server.request_received.wait(timeout=3.0))
        self._spin_until(lambda: False, timeout_sec=2.3)
        self.assertFalse(any(r.header.stamp.sec == 403 for r in self.results))
        self._spin_until(lambda: fake_server.active_requests == 0, timeout_sec=2.0)

        # 4. Recovery once server returns 200 OK
        fake_server.reset(status_code=200, delay_sec=0.0, response_text='Recovered cleanly.')
        self.pub.publish(self._make_image_msg(640, 480, sec=404, nanosec=0))
        res_404 = self._wait_for_stamp(404, timeout_sec=5.0)
        self.assertIsNotNone(res_404, 'Expected recovery inference result after 200 OK')
        assert res_404 is not None
        self.assertEqual(res_404.text, 'Recovered cleanly.')

    def test_05_gradio_ui_http_liveness(self, gradio_port: int) -> None:
        deadline = time.monotonic() + 5.0
        last_err: Exception | None = None
        while time.monotonic() < deadline:
            try:
                url = f'http://127.0.0.1:{gradio_port}/'
                with urllib.request.urlopen(url, timeout=2.0) as resp:
                    self.assertEqual(resp.status, 200)
                    html = resp.read().decode('utf-8', errors='replace')
                    self.assertIn('gradio', html.lower())
                    return
            except Exception as exc:  # noqa: BLE001
                last_err = exc
                time.sleep(0.1)
        self.fail(f'Gradio UI not reachable on port {gradio_port}: {last_err}')


@launch_testing.post_shutdown_test()
class TestShutdown:
    def test_exit_code(self, proc_info, fake_server: FakeOpenAIServer) -> None:
        fake_server.stop()
        launch_testing.asserts.assertExitCodes(proc_info)
