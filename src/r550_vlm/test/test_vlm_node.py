"""ROS 2 integration tests for r550_vlm node, schema manifest, and launch file."""

import base64
import io
import pathlib
import subprocess
import threading
import time

from ament_index_python.packages import (
    get_package_share_directory,
    get_resource,
    get_resources,
)
from PIL import Image as PilImage
import pytest
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import CompressedImage
from std_srvs.srv import Trigger
import yaml

from r550_msgs.msg import VlmResult
from r550_vlm.languages import SUPPORTED_LANGUAGES
from r550_vlm.vlm_node import VlmNode
from test_support import FakeOpenAIServer, find_free_port, spin_until


def _make_image_msg(
    width: int,
    height: int,
    sec: int,
    nanosec: int = 0,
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


def _set_node_params(
    client_node: rclpy.node.Node,
    target_node_name: str,
    params: list[tuple[str, object]],
    timeout_sec: float = 5.0,
) -> bool:
    cli = client_node.create_client(SetParameters, f'{target_node_name}/set_parameters')
    assert cli.wait_for_service(timeout_sec=timeout_sec)
    req = SetParameters.Request()
    for name, value in params:
        p = Parameter()
        p.name = name
        pv = ParameterValue()
        if isinstance(value, bool):
            pv.type = ParameterType.PARAMETER_BOOL
            pv.bool_value = value
        elif isinstance(value, int):
            pv.type = ParameterType.PARAMETER_INTEGER
            pv.integer_value = value
        elif isinstance(value, float):
            pv.type = ParameterType.PARAMETER_DOUBLE
            pv.double_value = value
        else:
            pv.type = ParameterType.PARAMETER_STRING
            pv.string_value = str(value)
        p.value = pv
        req.parameters.append(p)
    future = cli.call_async(req)
    deadline = time.monotonic() + timeout_sec
    while not future.done() and time.monotonic() < deadline:
        time.sleep(0.02)
    assert future.done(), 'Timed out waiting for set_parameters'
    res = future.result()
    client_node.destroy_client(cli)
    return all(r.successful for r in res.results)


class _RosHarness:
    def __init__(self, fake_server: FakeOpenAIServer, *, extra_params=None) -> None:
        from rclpy.parameter import Parameter as RclpyParameter

        overrides = [
            RclpyParameter('api_base_url', value=f'http://127.0.0.1:{fake_server.port}/v1'),
            RclpyParameter('interval_sec', value=0.25),
            RclpyParameter('timeout_sec', value=1.5),
        ]
        if extra_params:
            for k, v in extra_params.items():
                overrides.append(RclpyParameter(k, value=v))

        self.vlm_node = VlmNode(parameter_overrides=overrides)
        self.client_node = rclpy.create_node('test_vlm_client')
        self.results: list[VlmResult] = []
        self.pub = self.client_node.create_publisher(
            CompressedImage, '/camera/image/compressed', 10
        )
        self.sub = self.client_node.create_subscription(
            VlmResult, '/vlm/result', self._on_result, 10
        )
        self.executor = MultiThreadedExecutor(num_threads=2)
        self.executor.add_node(self.vlm_node)
        self.executor.add_node(self.client_node)
        self._spin_thread = threading.Thread(target=self.executor.spin, daemon=True)
        self._spin_thread.start()

        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            if self.pub.get_subscription_count() > 0 and self.sub.get_publisher_count() > 0:
                break
            time.sleep(0.02)
        assert self.pub.get_subscription_count() > 0
        assert self.sub.get_publisher_count() > 0

    def _on_result(self, msg: VlmResult) -> None:
        self.results.append(msg)

    def wait_for_stamp(self, sec: int, timeout_sec: float = 5.0) -> VlmResult | None:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            for r in list(self.results):
                if r.stamp.sec == sec:
                    return r
            time.sleep(0.02)
        return None

    def close(self) -> None:
        self.executor.shutdown()
        self._spin_thread.join(timeout=2.0)
        self.vlm_node.shutdown()
        self.vlm_node.destroy_node()
        self.client_node.destroy_node()


@pytest.fixture(scope='module', autouse=True)
def ros_context():
    rclpy.init()
    yield
    rclpy.try_shutdown()


def test_default_paused_makes_zero_http_calls_and_is_readonly_sidecar() -> None:
    server = FakeOpenAIServer(response_text='Should not run.')
    server.start()
    harness = _RosHarness(server)
    try:
        # Default paused must be True
        assert harness.vlm_node.get_parameter('paused').value is True

        # Verify read-only topic graph: only /camera/image/compressed sub, only /vlm/result pub
        subs = dict(harness.vlm_node.get_subscriber_names_and_types_by_node('r550_vlm', '/'))
        pubs = dict(harness.vlm_node.get_publisher_names_and_types_by_node('r550_vlm', '/'))
        assert '/camera/image/compressed' in subs
        assert '/vlm/result' in pubs
        for topic_name in pubs:
            assert 'cmd_vel' not in topic_name
            assert 'mission' not in topic_name

        # Publish frames while paused across >2 timer intervals
        harness.pub.publish(_make_image_msg(640, 480, sec=101))
        time.sleep(0.7)
        assert len(server.requests) == 0
        assert len(harness.results) == 0
    finally:
        harness.close()
        server.stop()


def test_unpause_emits_vlm_result_with_resized_image_and_live_params() -> None:
    server = FakeOpenAIServer(response_text='前方為直道。')
    server.start()
    harness = _RosHarness(server)
    try:
        assert _set_node_params(harness.client_node, '/r550_vlm', [('paused', False)])
        harness.pub.publish(_make_image_msg(1280, 960, sec=201, nanosec=500))

        res = harness.wait_for_stamp(201, timeout_sec=5.0)
        assert res is not None
        assert res.success is True
        assert res.error_message == ''
        assert res.stamp.sec == 201
        assert res.stamp.nanosec == 500
        assert res.response_text == '前方為直道。'
        assert res.latency_sec > 0.0
        assert res.language == 'Chinese - Traditional Chinese'
        assert res.model == 'qwen3.5:0.8b'

        decoded = PilImage.open(io.BytesIO(bytes(res.image.data)))
        assert decoded.format == 'JPEG'
        assert decoded.size == (640, 480)

        # Outbound OpenAI request matches
        req = server.requests[-1]
        assert req['messages'][0]['content'] == 'Always respond in Traditional Chinese.'
        url = req['messages'][1]['content'][1]['image_url']['url']
        assert base64.b64decode(url.split(',', 1)[1]) == bytes(res.image.data)

        # Live parameter update: language + prompt + max_tokens + max_image_size + model
        server.reset(response_text='直線コースです。')
        assert _set_node_params(
            harness.client_node,
            '/r550_vlm',
            [
                ('language', 'Japanese'),
                ('prompt', 'What is ahead?'),
                ('model', 'qwen3-vl:4b'),
                ('max_tokens', 64),
                ('max_image_size', 200),
                ('jpeg_quality', 75),
                ('timeout_sec', 2.5),
                ('interval_sec', 0.2),
                ('api_key', 'test-key'),
            ],
        )
        harness.pub.publish(_make_image_msg(400, 300, sec=202))
        res_jp = harness.wait_for_stamp(202, timeout_sec=5.0)
        assert res_jp is not None
        assert res_jp.language == 'Japanese'
        assert res_jp.prompt == 'What is ahead?'
        assert res_jp.model == 'qwen3-vl:4b'
        resized = PilImage.open(io.BytesIO(bytes(res_jp.image.data)))
        assert resized.size == (200, 150)
        assert server.requests[-1]['max_tokens'] == 64
        assert server.requests[-1]['messages'][0]['content'] == 'Always respond in Japanese.'

        # Invalid language parameter must be rejected
        assert (
            _set_node_params(harness.client_node, '/r550_vlm', [('language', 'NotALanguage')])
            is False
        )
    finally:
        harness.close()
        server.stop()


def test_single_in_flight_guard_drops_overlapping_ticks() -> None:
    server = FakeOpenAIServer(response_text='Slow OK.')
    server.delay_sec = 0.8
    server.start()
    harness = _RosHarness(server)
    try:
        assert _set_node_params(harness.client_node, '/r550_vlm', [('paused', False)])
        harness.pub.publish(_make_image_msg(640, 480, sec=301))
        assert server.in_flight_started.wait(timeout=3.0)

        # Publish frame 302 while 301 is still in flight across multiple 0.25s timer ticks
        harness.pub.publish(_make_image_msg(640, 480, sec=302))
        time.sleep(0.55)
        assert server.max_concurrent_requests == 1
        assert len(server.requests) == 1

        res_301 = harness.wait_for_stamp(301, timeout_sec=5.0)
        assert res_301 is not None and res_301.success is True
        assert server.max_concurrent_requests == 1

        # Next tick runs 302
        server.delay_sec = 0.0
        res_302 = harness.wait_for_stamp(302, timeout_sec=5.0)
        assert res_302 is not None and res_302.success is True
    finally:
        harness.close()
        server.stop()


def test_unload_model_pauses_before_sending_keep_alive_zero() -> None:
    server = FakeOpenAIServer(response_text='Loaded.')
    server.start()
    harness = _RosHarness(server)
    try:
        # Track paused state AT the exact moment /api/generate hits the server
        paused_at_unload_call: list[bool] = []
        orig_set = server.unload_received.set

        def _capture_paused() -> None:
            paused_at_unload_call.append(bool(harness.vlm_node.get_parameter('paused').value))
            orig_set()

        server.unload_received.set = _capture_paused  # type: ignore[method-assign]

        assert _set_node_params(harness.client_node, '/r550_vlm', [('paused', False)])
        cli = harness.client_node.create_client(Trigger, '/vlm/unload_model')
        assert cli.wait_for_service(timeout_sec=5.0)
        future = cli.call_async(Trigger.Request())
        deadline = time.monotonic() + 5.0
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        assert future.done()
        resp = future.result()
        harness.client_node.destroy_client(cli)

        assert resp.success is True
        assert harness.vlm_node.get_parameter('paused').value is True
        assert paused_at_unload_call == [True]
        assert server.unload_requests == [
            {'model': 'qwen3.5:0.8b', 'keep_alive': 0}
        ]

        # Confirm subsequent frames do NOT reload the model
        server.reset()
        harness.pub.publish(_make_image_msg(640, 480, sec=401))
        time.sleep(0.6)
        assert len(server.requests) == 0
    finally:
        harness.close()
        server.stop()


def test_offline_backend_publishes_failed_vlm_result_and_unload_stays_paused() -> None:
    closed_port = find_free_port()
    server = FakeOpenAIServer()
    server.port = closed_port  # never started -> connection refused
    harness = _RosHarness(server)
    try:
        assert _set_node_params(harness.client_node, '/r550_vlm', [('paused', False)])
        harness.pub.publish(_make_image_msg(640, 480, sec=501))

        # Offline backend must publish VlmResult(success=False) with concise error_message
        res = harness.wait_for_stamp(501, timeout_sec=1.5)
        assert res is not None
        assert res.success is False
        assert res.error_message != ''
        assert res.response_text == ''

        # Unload against offline Ollama pauses node and returns clear message without crashing
        cli = harness.client_node.create_client(Trigger, '/vlm/unload_model')
        assert cli.wait_for_service(timeout_sec=5.0)
        future = cli.call_async(Trigger.Request())
        deadline = time.monotonic() + 5.0
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        assert future.done()
        resp = future.result()
        harness.client_node.destroy_client(cli)

        assert harness.vlm_node.get_parameter('paused').value is True
        assert resp.success is False
        assert 'paused' in resp.message.lower()
    finally:
        harness.close()


def test_ament_index_settings_schema_and_launch_file() -> None:
    resources = get_resources('r550_settings_schema')
    assert 'r550_vlm' in resources
    content, _prefix = get_resource('r550_settings_schema', 'r550_vlm')
    share_dir = pathlib.Path(get_package_share_directory('r550_vlm'))
    schema_path = share_dir / content.strip()
    assert schema_path.is_file()
    assert (share_dir / 'settings_schema.yaml').is_file()

    schema = yaml.safe_load(schema_path.read_text(encoding='utf-8'))
    assert schema['group_id'] == 'vlm'
    assert schema['node'] == '/r550_vlm'
    field_map = {f['name']: f for f in schema['fields']}
    for required in ('paused', 'interval_sec', 'language', 'prompt', 'model', 'api_base_url'):
        assert required in field_map
    assert field_map['language']['type'] == 'select'
    assert len(field_map['language']['options']) == 119
    assert set(field_map['language']['options']) == set(SUPPORTED_LANGUAGES.keys())

    # Verify vlm_params.yaml defaults and 1-to-1 coverage with schema fields
    params_path = share_dir / 'config' / 'vlm_params.yaml'
    assert params_path.is_file()
    params_data = yaml.safe_load(params_path.read_text(encoding='utf-8'))
    ros_params = params_data['r550_vlm']['ros__parameters']
    assert ros_params['paused'] is True
    for field_name in field_map:
        assert field_name in ros_params, f'Schema field {field_name!r} missing from vlm_params.yaml'

    # Verify vlm.launch.py --show-args succeeds
    res = subprocess.run(
        ['ros2', 'launch', 'r550_vlm', 'vlm.launch.py', '--show-args'],
        capture_output=True,
        text=True,
        check=False,
    )
    assert res.returncode == 0, f'--show-args failed:\n{res.stdout}\n{res.stderr}'
    for arg_name in ('params_file', 'paused', 'interval_sec', 'api_base_url', 'model'):
        assert arg_name in res.stdout
