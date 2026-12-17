"""Read-only ROS 2 VLM sidecar node (/r550_vlm)."""

from collections.abc import Callable
from dataclasses import dataclass
import math
import threading
import time
from typing import Any

from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import CompressedImage
from std_srvs.srv import Trigger

from r550_msgs.msg import VlmResult
from r550_vlm.languages import (
    build_system_prompt,
    DEFAULT_LANGUAGE,
    is_supported_language,
)
from r550_vlm.openai_client import (
    DEFAULT_API_BASE_URL,
    DEFAULT_API_KEY,
    DEFAULT_MODEL,
    OpenAIVLMClient,
    ORIN_VLM_COLD_LOAD_TIMEOUT_SEC,
    unload_model,
)
from r550_vlm.preprocessing import preprocess_image

DEFAULT_PROMPT = 'Briefly describe the scene and the main objects in 1-2 sentences.'
_MAX_ERROR_MESSAGE_LEN = 256


def format_vlm_error_message(exc: BaseException, *, max_len: int = _MAX_ERROR_MESSAGE_LEN) -> str:
    """Format an exception into a concise single-line error message for VlmResult."""
    detail = ' '.join(str(exc).split())
    prefix = type(exc).__name__
    message = f'{prefix}: {detail}' if detail else prefix
    if len(message) > max_len:
        return f'{message[: max_len - 3]}...'
    return message


def _build_vlm_result(
    *,
    frame: CompressedImage,
    config: 'InferenceRequestConfig',
    latency_sec: float,
    success: bool,
    response_text: str,
    error_message: str,
    image: CompressedImage,
) -> VlmResult:
    result = VlmResult()
    result.stamp = frame.header.stamp
    result.prompt = config.prompt
    result.language = config.language
    result.model = config.model
    result.response_text = response_text
    result.latency_sec = latency_sec
    result.success = success
    result.error_message = error_message
    result.image = image
    return result


@dataclass(frozen=True)
class InferenceRequestConfig:
    """Immutable inference and preprocessing configuration snapshot for one tick."""

    prompt: str
    language: str
    model: str
    max_tokens: int
    timeout_sec: float
    max_image_size: int
    jpeg_quality: int
    api_base_url: str
    api_key: str


def _is_strict_int(value: Any) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


def _is_strict_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _positive_float_rule(name: str) -> Callable[[Any], str | None]:
    reason = f'{name} must be a finite number > 0'

    def _rule(value: Any) -> str | None:
        if not _is_strict_number(value):
            return reason
        num = float(value)
        if not math.isfinite(num) or num <= 0.0:
            return reason
        return None

    return _rule


def _int_range_rule(
    reason: str,
    *,
    min_val: int,
    max_val: int | None = None,
) -> Callable[[Any], str | None]:
    def _rule(value: Any) -> str | None:
        if not _is_strict_int(value) or value < min_val:
            return reason
        if max_val is not None and value > max_val:
            return reason
        return None

    return _rule


def _language_rule(value: Any) -> str | None:
    if not isinstance(value, str) or not is_supported_language(value):
        return f'Unsupported language key: {value!r}'
    return None


def _type_rule(expected_type: type, reason: str, *, non_empty: bool = False) -> Callable[[Any], str | None]:
    def _rule(value: Any) -> str | None:
        if not isinstance(value, expected_type):
            return reason
        if non_empty and isinstance(value, str) and not value.strip():
            return reason
        return None

    return _rule


_PARAMETER_RULES: dict[str, Callable[[Any], str | None]] = {
    'paused': _type_rule(bool, 'paused must be a boolean'),
    'interval_sec': _positive_float_rule('interval_sec'),
    'language': _language_rule,
    'prompt': _type_rule(str, 'prompt must be a string'),
    'api_base_url': _type_rule(str, 'api_base_url must be a non-empty string', non_empty=True),
    'api_key': _type_rule(str, 'api_key must be a string'),
    'model': _type_rule(str, 'model must be a non-empty string', non_empty=True),
    'max_tokens': _int_range_rule('max_tokens must be an integer >= 1', min_val=1),
    'timeout_sec': _positive_float_rule('timeout_sec'),
    'max_image_size': _int_range_rule('max_image_size must be an integer >= 1', min_val=1),
    'jpeg_quality': _int_range_rule(
        'jpeg_quality must be an integer between 1 and 100',
        min_val=1,
        max_val=100,
    ),
}


def _validate_parameter(name: str, value: Any) -> str | None:
    """Return an error reason string if (name, value) is invalid, else None."""
    rule = _PARAMETER_RULES.get(name)
    if rule is None:
        return None
    return rule(value)


class VlmNode(Node):
    """Read-only VLM sidecar node subscribing /camera/image/compressed and publishing /vlm/result."""

    def __init__(self, *, parameter_overrides: list[Parameter] | None = None) -> None:
        super().__init__('r550_vlm', parameter_overrides=parameter_overrides)

        self.declare_parameter('image_topic', '/camera/image/compressed')
        self.declare_parameter('result_topic', '/vlm/result')
        self.declare_parameter('api_base_url', DEFAULT_API_BASE_URL)
        self.declare_parameter('api_key', DEFAULT_API_KEY)
        self.declare_parameter('model', DEFAULT_MODEL)
        self.declare_parameter('interval_sec', 5.0)
        self.declare_parameter('prompt', DEFAULT_PROMPT)
        self.declare_parameter('language', DEFAULT_LANGUAGE)
        self.declare_parameter('paused', True)
        self.declare_parameter('max_tokens', 128)
        self.declare_parameter('timeout_sec', ORIN_VLM_COLD_LOAD_TIMEOUT_SEC)
        self.declare_parameter('max_image_size', 640)
        self.declare_parameter('jpeg_quality', 85)

        for param_name in _PARAMETER_RULES:
            err = _validate_parameter(param_name, self.get_parameter(param_name).value)
            if err is not None:
                raise ValueError(f'Invalid initial parameter {param_name!r}: {err}')

        image_topic = str(self.get_parameter('image_topic').value)
        result_topic = str(self.get_parameter('result_topic').value)
        api_base_url = str(self.get_parameter('api_base_url').value)
        api_key = str(self.get_parameter('api_key').value)
        timeout_sec = float(self.get_parameter('timeout_sec').value)
        interval_sec = float(self.get_parameter('interval_sec').value)
        paused = bool(self.get_parameter('paused').value)

        self._state_lock = threading.Lock()
        self._timer_lock = threading.Lock()
        self._shutting_down = False
        self._latest_frame: CompressedImage | None = None
        self._in_flight = False
        self._paused = paused

        self._client = OpenAIVLMClient(
            base_url=api_base_url,
            api_key=api_key,
            timeout=timeout_sec,
        )

        self._result_pub = self.create_publisher(VlmResult, result_topic, 10)
        self._image_sub = self.create_subscription(
            CompressedImage,
            image_topic,
            self._on_image,
            10,
        )
        self._unload_srv = self.create_service(
            Trigger,
            '/vlm/unload_model',
            self._on_unload_model,
        )
        self._timer = None if paused else self.create_timer(interval_sec, self._on_timer)

        self.add_on_set_parameters_callback(self._on_set_parameters)
        self.add_post_set_parameters_callback(self._on_post_set_parameters)

    def _on_set_parameters(self, params: list[Parameter]) -> SetParametersResult:
        for param in params:
            err = _validate_parameter(param.name, param.value)
            if err is not None:
                return SetParametersResult(successful=False, reason=err)
        return SetParametersResult(successful=True)

    def _on_post_set_parameters(self, params: list[Parameter]) -> None:
        changed = {param.name for param in params}
        with self._state_lock:
            if 'paused' in changed:
                self._paused = bool(self.get_parameter('paused').value)

        if 'interval_sec' in changed or 'paused' in changed:
            self._reschedule_timer()

    def _reschedule_timer(self) -> None:
        with self._timer_lock:
            if self._timer is not None:
                self.destroy_timer(self._timer)
                self._timer = None
            with self._state_lock:
                paused = self._paused or self._shutting_down
            if not paused:
                interval_sec = float(self.get_parameter('interval_sec').value)
                self._timer = self.create_timer(interval_sec, self._on_timer)

    def _on_unload_model(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        """Pause inference FIRST, then send keep_alive=0 to Ollama /api/generate."""
        set_results = self.set_parameters(
            [Parameter('paused', Parameter.Type.BOOL, True)]
        )
        if not all(res.successful for res in set_results):
            response.success = False
            response.message = 'Failed to pause VLM node before unload.'
            return response

        cfg = self._snapshot_request_config()
        ok, detail = unload_model(
            api_base_url=cfg.api_base_url,
            model=cfg.model,
            timeout=min(cfg.timeout_sec, 10.0),
        )
        response.success = ok
        response.message = f'Inference paused; {detail}'
        if not ok:
            self.get_logger().warning(response.message)
        return response

    def _on_image(self, msg: CompressedImage) -> None:
        with self._state_lock:
            self._latest_frame = msg

    def _snapshot_request_config(self) -> InferenceRequestConfig:
        return InferenceRequestConfig(
            prompt=str(self.get_parameter('prompt').value),
            language=str(self.get_parameter('language').value),
            model=str(self.get_parameter('model').value),
            max_tokens=int(self.get_parameter('max_tokens').value),
            timeout_sec=float(self.get_parameter('timeout_sec').value),
            max_image_size=int(self.get_parameter('max_image_size').value),
            jpeg_quality=int(self.get_parameter('jpeg_quality').value),
            api_base_url=str(self.get_parameter('api_base_url').value),
            api_key=str(self.get_parameter('api_key').value),
        )

    def _on_timer(self) -> None:
        with self._state_lock:
            if self._paused or self._shutting_down:
                return
            if self._in_flight:
                self.get_logger().debug('Skipping tick: previous inference still in flight.')
                return
            if self._latest_frame is None:
                return
            frame = self._latest_frame
            self._in_flight = True

        request_cfg = self._snapshot_request_config()
        worker = threading.Thread(
            target=self._run_inference,
            args=(frame, request_cfg),
            daemon=True,
        )
        worker.start()

    def _run_inference(self, frame: CompressedImage, config: InferenceRequestConfig) -> None:
        start_time = time.monotonic()
        compressed = CompressedImage()
        try:
            preprocessed = preprocess_image(
                frame,
                max_image_size=config.max_image_size,
                jpeg_quality=config.jpeg_quality,
            )
            compressed.header.stamp = frame.header.stamp
            compressed.header.frame_id = frame.header.frame_id
            compressed.format = 'jpeg'
            compressed.data = preprocessed.jpeg_bytes

            self._client.reconfigure(
                base_url=config.api_base_url,
                api_key=config.api_key,
                timeout=config.timeout_sec,
            )
            system_prompt = build_system_prompt(config.language)
            response_text = self._client.infer_image(
                data_url=preprocessed.data_url,
                prompt=config.prompt,
                system_prompt=system_prompt,
                model=config.model,
                max_tokens=config.max_tokens,
                timeout=config.timeout_sec,
            )
            result = _build_vlm_result(
                frame=frame,
                config=config,
                latency_sec=float(time.monotonic() - start_time),
                success=True,
                response_text=response_text,
                error_message='',
                image=compressed,
            )
        except Exception as exc:  # noqa: BLE001
            error_msg = format_vlm_error_message(exc)
            self.get_logger().warning(f'VLM inference failed: {error_msg}')
            # Why: publish explicit failure status so /vlm/result consumers can surface
            # preprocessing, timeout, or empty-response errors instead of stalling silently.
            result = _build_vlm_result(
                frame=frame,
                config=config,
                latency_sec=float(time.monotonic() - start_time),
                success=False,
                response_text='',
                error_message=error_msg,
                image=compressed,
            )
        finally:
            with self._state_lock:
                self._in_flight = False

        with self._state_lock:
            if self._paused or self._shutting_down:
                return
        self._result_pub.publish(result)

    def shutdown(self) -> None:
        """Stop timers cleanly on node shutdown."""
        with self._state_lock:
            self._shutting_down = True
        with self._timer_lock:
            if self._timer is not None:
                self.destroy_timer(self._timer)
                self._timer = None


def main(args=None) -> None:
    """Entry point for the r550_vlm executable."""
    rclpy.init(args=args)
    node = VlmNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
