"""Black-box seam tests for Ticket 02: qwen3.5:0.8b defaults, reasoning_effort='none', and explicit errors."""

from dataclasses import dataclass, field
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import importlib
import io
import json
import pathlib
import sys
import threading
import types
from typing import Any

from PIL import Image as PilImage
import pytest
import yaml


def _ensure_ros_stubs() -> None:
    """Install minimal ROS 2 stubs when rclpy/r550_msgs/sensor_msgs are absent (e.g. Windows host)."""
    try:
        import rclpy  # noqa: F401
        import r550_msgs.msg  # noqa: F401
        import sensor_msgs.msg  # noqa: F401
        return
    except ModuleNotFoundError:
        pass

    @dataclass
    class _Stamp:
        sec: int = 0
        nanosec: int = 0

    @dataclass
    class _Header:
        stamp: _Stamp = field(default_factory=_Stamp)
        frame_id: str = ''

    @dataclass
    class _CompressedImage:
        header: _Header = field(default_factory=_Header)
        format: str = ''
        data: bytes = b''

    @dataclass
    class _VlmResult:
        stamp: _Stamp = field(default_factory=_Stamp)
        prompt: str = ''
        language: str = ''
        model: str = ''
        response_text: str = ''
        latency_sec: float = 0.0
        success: bool = False
        error_message: str = ''
        image: _CompressedImage = field(default_factory=_CompressedImage)

    @dataclass
    class _SetParametersResult:
        successful: bool = True
        reason: str = ''

    class _Parameter:
        class Type:
            BOOL = 1

        def __init__(self, name: str, _ptype: Any = None, value: Any = None) -> None:
            self.name = name
            self.value = value

    class _Logger:
        def debug(self, _msg: str) -> None:
            pass

        def warning(self, _msg: str) -> None:
            pass

    class _Publisher:
        def __init__(self) -> None:
            self.published: list[Any] = []

        def publish(self, msg: Any) -> None:
            self.published.append(msg)

    class _Node:
        def __init__(self, _name: str, *, parameter_overrides: list[Any] | None = None) -> None:
            self._params: dict[str, Any] = {}
            self._overrides = {p.name: p.value for p in (parameter_overrides or [])}
            self._logger = _Logger()

        def declare_parameter(self, name: str, default: Any) -> None:
            self._params[name] = self._overrides.get(name, default)

        def get_parameter(self, name: str) -> _Parameter:
            return _Parameter(name, value=self._params[name])

        def set_parameters(self, params: list[Any]) -> list[_SetParametersResult]:
            for p in params:
                self._params[p.name] = p.value
            return [_SetParametersResult(successful=True)]

        def create_publisher(self, *_args: Any, **_kwargs: Any) -> _Publisher:
            return _Publisher()

        def create_subscription(self, *_args: Any, **_kwargs: Any) -> object:
            return object()

        def create_service(self, *_args: Any, **_kwargs: Any) -> object:
            return object()

        def create_timer(self, *_args: Any, **_kwargs: Any) -> object:
            return object()

        def destroy_timer(self, _timer: Any) -> None:
            pass

        def add_on_set_parameters_callback(self, _cb: Any) -> None:
            pass

        def add_post_set_parameters_callback(self, _cb: Any) -> None:
            pass

        def get_logger(self) -> _Logger:
            return self._logger

    class _Trigger:
        class Request:
            pass

        class Response:
            success: bool = False
            message: str = ''

    def _mod(name: str, **attrs: Any) -> types.ModuleType:
        m = types.ModuleType(name)
        for k, v in attrs.items():
            setattr(m, k, v)
        return m

    rclpy_mod = _mod('rclpy', init=lambda **_kw: None, spin=lambda _n: None, try_shutdown=lambda: None)
    rclpy_exec = _mod('rclpy.executors', ExternalShutdownException=Exception)
    rclpy_node = _mod('rclpy.node', Node=_Node)
    rclpy_param = _mod('rclpy.parameter', Parameter=_Parameter)
    rcl_if = _mod('rcl_interfaces')
    rcl_if_msg = _mod('rcl_interfaces.msg', SetParametersResult=_SetParametersResult)
    sensor = _mod('sensor_msgs')
    sensor_msg = _mod('sensor_msgs.msg', CompressedImage=_CompressedImage)
    std_srvs = _mod('std_srvs')
    std_srvs_srv = _mod('std_srvs.srv', Trigger=_Trigger)
    r550_msgs = _mod('r550_msgs')
    r550_msgs_msg = _mod('r550_msgs.msg', VlmResult=_VlmResult)

    for name, module in (
        ('rclpy', rclpy_mod),
        ('rclpy.executors', rclpy_exec),
        ('rclpy.node', rclpy_node),
        ('rclpy.parameter', rclpy_param),
        ('rcl_interfaces', rcl_if),
        ('rcl_interfaces.msg', rcl_if_msg),
        ('sensor_msgs', sensor),
        ('sensor_msgs.msg', sensor_msg),
        ('std_srvs', std_srvs),
        ('std_srvs.srv', std_srvs_srv),
        ('r550_msgs', r550_msgs),
        ('r550_msgs.msg', r550_msgs_msg),
    ):
        sys.modules.setdefault(name, module)


_ensure_ros_stubs()

from sensor_msgs.msg import CompressedImage  # noqa: E402
from r550_vlm.openai_client import (  # noqa: E402
    DEFAULT_MODEL,
    ORIN_VLM_COLD_LOAD_TIMEOUT_SEC,
    OpenAIVLMClient,
    infer_image,
)
from r550_vlm.vlm_node import (  # noqa: E402
    InferenceRequestConfig,
    VlmNode,
    format_vlm_error_message,
)

_PKG_ROOT = pathlib.Path(__file__).resolve().parent.parent

# Spec constants from docs/REFERENCE.md and docs/PHYSICAL_DEFECTS.md
# Ref: docs/REFERENCE.md#ENV-CONFIG
EXPECTED_DEFAULT_MODEL = 'qwen3.5:0.8b'
# Ref: docs/PHYSICAL_DEFECTS.md#PHY-12
EXPECTED_TIMEOUT_SEC = 300.0
# Ref: docs/PHYSICAL_DEFECTS.md#PHY-12
EXPECTED_SCHEMA_TIMEOUT_MAX_SEC = 600.0


def _sample_jpeg_bytes() -> bytes:
    img = PilImage.new('RGB', (64, 48), color=(20, 140, 200))
    buf = io.BytesIO()
    img.save(buf, format='JPEG', quality=85)
    return buf.getvalue()


class _FakeChatServer:
    """Minimal ThreadingHTTPServer recording OpenAI /v1/chat/completions JSON payloads."""

    def __init__(self, *, response_content: str = 'OK', status_code: int = 200) -> None:
        self.response_content = response_content
        self.status_code = status_code
        self.requests: list[dict[str, Any]] = []
        self._lock = threading.Lock()
        self._server: ThreadingHTTPServer | None = None
        self._thread: threading.Thread | None = None
        self.port = 0

    def start(self) -> int:
        parent = self

        class _Handler(BaseHTTPRequestHandler):
            def log_message(self, format, *args):  # noqa: A002
                return

            def do_POST(self):  # noqa: N802
                length = int(self.headers.get('Content-Length', '0'))
                payload = json.loads(self.rfile.read(length).decode('utf-8'))
                with parent._lock:
                    parent.requests.append(payload)
                    status = parent.status_code
                    content = parent.response_content

                if status != 200:
                    body = json.dumps({'error': {'message': 'simulated backend error'}}).encode('utf-8')
                    self.send_response(status)
                else:
                    body = json.dumps(
                        {
                            'id': 'chatcmpl-ticket02',
                            'object': 'chat.completion',
                            'created': 0,
                            'model': payload.get('model', ''),
                            'choices': [
                                {
                                    'index': 0,
                                    'message': {'role': 'assistant', 'content': content},
                                    'finish_reason': 'stop',
                                }
                            ],
                        }
                    ).encode('utf-8')
                    self.send_response(200)

                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)

        self._server = ThreadingHTTPServer(('127.0.0.1', 0), _Handler)
        self.port = self._server.server_address[1]
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True)
        self._thread.start()
        return self.port

    def stop(self) -> None:
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._server = None


def test_defaults_across_client_yaml_schema_and_node() -> None:
    assert DEFAULT_MODEL == EXPECTED_DEFAULT_MODEL
    assert ORIN_VLM_COLD_LOAD_TIMEOUT_SEC == EXPECTED_TIMEOUT_SEC

    client = OpenAIVLMClient()
    assert client._timeout == EXPECTED_TIMEOUT_SEC

    params_data = yaml.safe_load((_PKG_ROOT / 'config' / 'vlm_params.yaml').read_text(encoding='utf-8'))
    ros_params = params_data['r550_vlm']['ros__parameters']
    assert ros_params['model'] == EXPECTED_DEFAULT_MODEL
    assert ros_params['timeout_sec'] == EXPECTED_TIMEOUT_SEC

    schema_data = yaml.safe_load((_PKG_ROOT / 'config' / 'settings_schema.yaml').read_text(encoding='utf-8'))
    field_map = {f['name']: f for f in schema_data['fields']}
    assert field_map['timeout_sec']['max'] == EXPECTED_SCHEMA_TIMEOUT_MAX_SEC

    node = VlmNode()
    assert node.get_parameter('model').value == EXPECTED_DEFAULT_MODEL
    assert node.get_parameter('timeout_sec').value == EXPECTED_TIMEOUT_SEC


@pytest.mark.parametrize('model_name', ['qwen3.5:0.8b', 'Qwen3.5:2b', 'qwen3.5:0.8b-q4_K_M'])
def test_qwen35_injects_reasoning_effort_none_over_http(model_name: str) -> None:
    # Ref: docs/PHYSICAL_DEFECTS.md#PHY-13
    server = _FakeChatServer(response_content='Clear track ahead.')
    port = server.start()
    try:
        text = infer_image(
            jpeg_bytes=_sample_jpeg_bytes(),
            prompt='Describe.',
            system_prompt='Always respond in English.',
            api_base_url=f'http://127.0.0.1:{port}/v1',
            model=model_name,
            timeout_sec=5.0,
        )
        assert text == 'Clear track ahead.'
        assert len(server.requests) == 1
        assert server.requests[0].get('reasoning_effort') == 'none'
    finally:
        server.stop()


@pytest.mark.parametrize('model_name', ['qwen3-vl:2b-instruct-q8_0', 'gpt-4o-mini'])
def test_non_qwen35_does_not_inject_reasoning_effort_over_http(model_name: str) -> None:
    server = _FakeChatServer(response_content='Clear track ahead.')
    port = server.start()
    try:
        text = infer_image(
            jpeg_bytes=_sample_jpeg_bytes(),
            prompt='Describe.',
            system_prompt='Always respond in English.',
            api_base_url=f'http://127.0.0.1:{port}/v1',
            model=model_name,
            timeout_sec=5.0,
        )
        assert text == 'Clear track ahead.'
        assert len(server.requests) == 1
        assert 'reasoning_effort' not in server.requests[0]
    finally:
        server.stop()


@pytest.mark.parametrize('empty_content', ['', '   ', '\n\t  '])
def test_empty_or_whitespace_content_raises_error(empty_content: str) -> None:
    # Ref: docs/PHYSICAL_DEFECTS.md#PHY-13
    server = _FakeChatServer(response_content=empty_content)
    port = server.start()
    try:
        with pytest.raises(ValueError, match='empty'):
            infer_image(
                jpeg_bytes=_sample_jpeg_bytes(),
                prompt='Describe.',
                system_prompt='Always respond in English.',
                api_base_url=f'http://127.0.0.1:{port}/v1',
                model='qwen3.5:0.8b',
                timeout_sec=5.0,
            )
    finally:
        server.stop()


def test_format_vlm_error_message_is_concise_single_line_and_bounded() -> None:
    msg = format_vlm_error_message(ValueError('line1\n  line2\tline3'))
    assert msg == 'ValueError: line1 line2 line3'
    assert '\n' not in msg

    long_msg = format_vlm_error_message(RuntimeError('x' * 500))
    assert len(long_msg) == 256
    assert long_msg.endswith('...')


def test_vlm_node_publishes_explicit_failure_on_preprocessing_and_inference_errors() -> None:
    server = _FakeChatServer(response_content='')
    port = server.start()
    try:
        node = VlmNode()
        node._paused = False  # unpause for direct _run_inference seam check

        cfg = InferenceRequestConfig(
            prompt='Describe.',
            language='English',
            model='qwen3.5:0.8b',
            max_tokens=128,
            timeout_sec=5.0,
            max_image_size=640,
            jpeg_quality=85,
            api_base_url=f'http://127.0.0.1:{port}/v1',
            api_key='ollama',
        )

        # 1. Preprocessing failure: empty CompressedImage data
        bad_frame = CompressedImage()
        bad_frame.header.stamp.sec = 10
        bad_frame.data = b''
        node._in_flight = True
        node._run_inference(bad_frame, cfg)
        assert node._in_flight is False
        assert len(node._result_pub.published) == 1
        r1 = node._result_pub.published[-1]
        assert r1.success is False
        assert r1.response_text == ''
        assert 'ValueError' in r1.error_message

        # 2. Inference failure: empty content from fake OpenAI server
        good_frame = CompressedImage()
        good_frame.header.stamp.sec = 20
        good_frame.format = 'jpeg'
        good_frame.data = _sample_jpeg_bytes()
        node._in_flight = True
        node._run_inference(good_frame, cfg)
        assert node._in_flight is False
        assert len(node._result_pub.published) == 2
        r2 = node._result_pub.published[-1]
        assert r2.success is False
        assert r2.response_text == ''
        assert 'ValueError' in r2.error_message and 'empty' in r2.error_message

        # 3. Inference success after server returns non-empty content
        server.response_content = 'Track is clear.'
        good_frame2 = CompressedImage()
        good_frame2.header.stamp.sec = 30
        good_frame2.format = 'jpeg'
        good_frame2.data = _sample_jpeg_bytes()
        node._in_flight = True
        node._run_inference(good_frame2, cfg)
        assert len(node._result_pub.published) == 3
        r3 = node._result_pub.published[-1]
        assert r3.success is True
        assert r3.error_message == ''
        assert r3.response_text == 'Track is clear.'
    finally:
        server.stop()
