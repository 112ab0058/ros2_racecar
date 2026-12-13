"""ROS 2 VLM inference node with dynamic parameters, pause control, and rolling history."""

from collections import deque
from collections.abc import Callable
from dataclasses import dataclass, field, replace
import math
import os
import threading
import time
from typing import Any

from qwen3vl_interfaces.msg import InferenceResult
from qwen3vl_ros.gradio_ui import (
    GradioUIServer,
    HistoryEntry,
    LiveResultSnapshot,
    PipelineStatus,
    RuntimeConfig,
    UiState,
)
from qwen3vl_ros.languages import (
    build_system_prompt,
    DEFAULT_LANGUAGE,
    is_supported_language,
)
from qwen3vl_ros.openai_client import OpenAIVLMClient
from qwen3vl_ros.preprocessing import preprocess_image
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import CompressedImage

DEFAULT_PROMPT = 'Briefly describe the scene and the main objects in 1-2 sentences.'


@dataclass
class _PendingParamUpdate:
    """Parameter update queued from a non-ROS thread onto the rclpy executor thread."""

    params: list[Parameter]
    done: threading.Event = field(default_factory=threading.Event)
    result: tuple[bool, str] = (False, '')
    cancelled: bool = False


@dataclass(frozen=True)
class InferenceRequestConfig:
    """Immutable inference and preprocessing configuration snapshot for one tick."""

    prompt: str
    language: str
    model: str
    max_tokens: int
    timeout: float
    max_image_size: int
    jpeg_quality: int
    api_base_url: str
    api_key: str


def _is_strict_int(value: Any) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


def _is_strict_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _positive_float_rule(name: str) -> Callable[[Any], tuple[Any, str | None]]:
    reason = f'{name} must be a finite number > 0'

    def _rule(value: Any) -> tuple[Any, str | None]:
        if not _is_strict_number(value):
            return None, reason
        num = float(value)
        if not math.isfinite(num) or num <= 0.0:
            return None, reason
        return num, None

    return _rule


def _int_range_rule(
    reason: str,
    *,
    min_val: int,
    max_val: int | None = None,
) -> Callable[[Any], tuple[Any, str | None]]:
    def _rule(value: Any) -> tuple[Any, str | None]:
        if not _is_strict_int(value) or value < min_val:
            return None, reason
        if max_val is not None and value > max_val:
            return None, reason
        return int(value), None

    return _rule


def _language_rule(value: Any) -> tuple[Any, str | None]:
    if not isinstance(value, str) or not is_supported_language(value):
        return None, f'Unsupported language key: {value!r}'
    return value, None


def _type_rule(expected_type: type, reason: str) -> Callable[[Any], tuple[Any, str | None]]:
    def _rule(value: Any) -> tuple[Any, str | None]:
        if not isinstance(value, expected_type):
            return None, reason
        return value, None

    return _rule


_PARAMETER_RULES: dict[str, Callable[[Any], tuple[Any, str | None]]] = {
    'interval': _positive_float_rule('interval'),
    'language': _language_rule,
    'paused': _type_rule(bool, 'paused must be a boolean'),
    'history_size': _int_range_rule('history_size must be an integer >= 1', min_val=1),
    'max_image_size': _int_range_rule('max_image_size must be an integer > 0', min_val=1),
    'jpeg_quality': _int_range_rule(
        'jpeg_quality must be an integer between 1 and 100',
        min_val=1,
        max_val=100,
    ),
    'max_tokens': _int_range_rule('max_tokens must be an integer >= 1', min_val=1),
    'timeout': _positive_float_rule('timeout'),
    'prompt': _type_rule(str, 'prompt must be a string'),
}


def _coerce_and_validate_parameter(name: str, value: Any) -> tuple[Any, str | None]:
    """Coerce and validate a parameter value against the shared _PARAMETER_RULES table."""
    rule = _PARAMETER_RULES.get(name)
    if rule is None:
        return value, None
    return rule(value)


def _validate_parameter(name: str, value: Any) -> str | None:
    """Return an error reason string if (name, value) is invalid, else None."""
    _, err = _coerce_and_validate_parameter(name, value)
    return err


class VlmNode(Node):
    """Subscribes to camera frames and publishes VLM descriptions to /qwen3vl/result."""

    def __init__(self, *, parameter_overrides: list[Parameter] | None = None) -> None:
        super().__init__('vlm_node', parameter_overrides=parameter_overrides)

        default_gradio_port = int(os.environ.get('GRADIO_SERVER_PORT', '7860'))

        self.declare_parameter('image_topic', '/camera/image/compressed')
        self.declare_parameter('result_topic', '/qwen3vl/result')
        self.declare_parameter('api_base_url', 'http://127.0.0.1:11434/v1')
        self.declare_parameter('api_key', 'ollama')
        self.declare_parameter('model', 'qwen3-vl:2b-instruct-q8_0')
        self.declare_parameter('interval', 5.0)
        self.declare_parameter('prompt', DEFAULT_PROMPT)
        self.declare_parameter('language', DEFAULT_LANGUAGE)
        self.declare_parameter('paused', False)
        self.declare_parameter('history_size', 50)
        self.declare_parameter('max_tokens', 128)
        self.declare_parameter('timeout', 180.0)
        self.declare_parameter('max_image_size', 640)
        self.declare_parameter('jpeg_quality', 85)
        self.declare_parameter('gradio_port', default_gradio_port)

        for param_name in _PARAMETER_RULES:
            err = _validate_parameter(param_name, self.get_parameter(param_name).value)
            if err is not None:
                raise ValueError(f'Invalid initial parameter {param_name!r}: {err}')

        image_topic = str(self.get_parameter('image_topic').value)
        result_topic = str(self.get_parameter('result_topic').value)
        api_base_url = str(self.get_parameter('api_base_url').value)
        api_key = str(self.get_parameter('api_key').value)
        timeout = float(self.get_parameter('timeout').value)
        interval = float(self.get_parameter('interval').value)
        paused = bool(self.get_parameter('paused').value)
        history_size = int(self.get_parameter('history_size').value)

        self._state_lock = threading.Lock()
        self._timer_lock = threading.Lock()
        self._pending_param_lock = threading.Lock()
        self._pending_param_updates: deque[_PendingParamUpdate] = deque()
        self._shutting_down = False
        self._ros_thread_id: int | None = None
        self._latest_frame: CompressedImage | None = None
        self._in_flight = False
        self._paused = paused
        self._has_completed_inference = False
        self._history_size = history_size
        self._history: deque[HistoryEntry] = deque(maxlen=history_size)
        self._ui_snapshot = LiveResultSnapshot(
            status_code=PipelineStatus.PAUSED if paused else PipelineStatus.WAITING_FOR_FRAME,
            language=str(self.get_parameter('language').value),
            model=str(self.get_parameter('model').value),
            prompt=str(self.get_parameter('prompt').value),
        )

        self._client = OpenAIVLMClient(
            base_url=api_base_url,
            api_key=api_key,
            timeout=timeout,
        )

        self._result_pub = self.create_publisher(InferenceResult, result_topic, 10)
        self._image_sub = self.create_subscription(
            CompressedImage,
            image_topic,
            self._on_image,
            10,
        )
        self._timer = None if paused else self.create_timer(interval, self._on_timer)
        self._param_guard = self.create_guard_condition(self._process_pending_param_updates)

        self.add_on_set_parameters_callback(self._on_set_parameters)
        self.add_post_set_parameters_callback(self._on_post_set_parameters)

        gradio_port = int(self.get_parameter('gradio_port').value)
        self._ui_server = GradioUIServer(
            state_provider=self.get_ui_state,
            param_updater=self.apply_runtime_params,
            unload_callback=self.unload_model,
            port=gradio_port,
        )
        self._ui_server.start()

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
                if self._paused:
                    self._ui_snapshot = replace(
                        self._ui_snapshot,
                        status_code=PipelineStatus.PAUSED,
                        status_detail='',
                    )
                elif self._ui_snapshot.status_code == PipelineStatus.PAUSED:
                    next_status = (
                        PipelineStatus.ACTIVE
                        if (self._has_completed_inference or self._latest_frame is not None)
                        else PipelineStatus.WAITING_FOR_FRAME
                    )
                    self._ui_snapshot = replace(
                        self._ui_snapshot,
                        status_code=next_status,
                        status_detail='',
                    )
            if 'history_size' in changed:
                new_size = int(self.get_parameter('history_size').value)
                self._history_size = new_size
                self._history = deque(list(self._history)[-new_size:], maxlen=new_size)

        if 'interval' in changed or 'paused' in changed:
            self._reschedule_timer()

    def _reschedule_timer(self) -> None:
        with self._timer_lock:
            if self._timer is not None:
                self.destroy_timer(self._timer)
                self._timer = None
            with self._state_lock:
                paused = self._paused
            if not paused:
                interval = float(self.get_parameter('interval').value)
                self._timer = self.create_timer(interval, self._on_timer)

    def get_runtime_config(self) -> RuntimeConfig:
        """Return authoritative ROS 2 parameter values for runtime controls."""
        return RuntimeConfig(
            interval=float(self.get_parameter('interval').value),
            prompt=str(self.get_parameter('prompt').value),
            language=str(self.get_parameter('language').value),
            paused=bool(self.get_parameter('paused').value),
            history_size=int(self.get_parameter('history_size').value),
            model=str(self.get_parameter('model').value),
        )

    def get_ui_snapshot(self) -> LiveResultSnapshot:
        """Return the latest result and pipeline status snapshot."""
        with self._state_lock:
            return self._ui_snapshot

    def get_history(self) -> list[HistoryEntry]:
        """Return rolling session history entries ordered newest-first."""
        with self._state_lock:
            return list(reversed(self._history))

    def get_ui_state(self) -> UiState:
        """Return combined snapshot, newest-first history, and authoritative config."""
        config = self.get_runtime_config()
        with self._state_lock:
            return UiState(
                snapshot=self._ui_snapshot,
                history=tuple(reversed(self._history)),
                config=config,
            )

    def _apply_params_on_ros_thread(self, params: list[Parameter]) -> tuple[bool, str]:
        result = self.set_parameters_atomically(params)
        return bool(result.successful), str(result.reason)

    def _process_pending_param_updates(self) -> None:
        self._ros_thread_id = threading.get_ident()
        while True:
            with self._pending_param_lock:
                if not self._pending_param_updates:
                    return
                item = self._pending_param_updates.popleft()
                if item.cancelled:
                    continue
            try:
                item.result = self._apply_params_on_ros_thread(item.params)
            except Exception as exc:  # noqa: BLE001
                item.result = (False, str(exc))
            finally:
                item.done.set()

    def apply_runtime_params(self, updates: dict[str, Any]) -> tuple[bool, str]:
        """Validate and apply runtime parameter updates on the ROS executor thread."""
        params: list[Parameter] = []
        for name, value in updates.items():
            coerced, err = _coerce_and_validate_parameter(name, value)
            if err is not None:
                return False, err
            params.append(Parameter(name, value=coerced))

        if threading.get_ident() == self._ros_thread_id:
            return self._apply_params_on_ros_thread(params)

        item = _PendingParamUpdate(params=params)
        with self._pending_param_lock:
            if self._shutting_down:
                return False, 'Node is shutting down'
            self._pending_param_updates.append(item)
        self._param_guard.trigger()

        if not item.done.wait(timeout=5.0):
            with self._pending_param_lock:
                item.cancelled = True
            return False, 'Timed out waiting for ROS executor to apply parameters'
        return item.result

    def unload_model(self) -> tuple[bool, str]:
        """Pause inference first, then request Ollama to unload the active model."""
        ok, err = self.apply_runtime_params({'paused': True})
        if not ok:
            return False, err

        cfg = self._snapshot_request_config()
        try:
            self._client.unload_model(
                base_url=cfg.api_base_url,
                model=cfg.model,
                timeout=min(cfg.timeout, 10.0),
            )
            return True, ''
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(f'Model unload request failed: {exc}')
            return False, str(exc)

    def _on_image(self, msg: CompressedImage) -> None:
        self._ros_thread_id = threading.get_ident()
        with self._state_lock:
            self._latest_frame = msg

    def _snapshot_request_config(self) -> InferenceRequestConfig:
        """Snapshot runtime parameters atomically at trigger start (forward-only updates)."""
        return InferenceRequestConfig(
            prompt=str(self.get_parameter('prompt').value),
            language=str(self.get_parameter('language').value),
            model=str(self.get_parameter('model').value),
            max_tokens=int(self.get_parameter('max_tokens').value),
            timeout=float(self.get_parameter('timeout').value),
            max_image_size=int(self.get_parameter('max_image_size').value),
            jpeg_quality=int(self.get_parameter('jpeg_quality').value),
            api_base_url=str(self.get_parameter('api_base_url').value),
            api_key=str(self.get_parameter('api_key').value),
        )

    def _on_timer(self) -> None:
        self._ros_thread_id = threading.get_ident()
        with self._state_lock:
            if self._paused:
                return
            if self._in_flight:
                self.get_logger().debug('Skipping tick: previous inference still in flight.')
                self._ui_snapshot = replace(
                    self._ui_snapshot,
                    status_code=PipelineStatus.BUSY,
                    status_detail='',
                )
                return
            if self._latest_frame is None:
                self._ui_snapshot = replace(
                    self._ui_snapshot,
                    status_code=PipelineStatus.WAITING_FOR_FRAME,
                    status_detail='',
                )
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
        try:
            start_time = time.monotonic()
            preprocessed = preprocess_image(
                frame,
                max_image_size=config.max_image_size,
                jpeg_quality=config.jpeg_quality,
            )
            self._client.reconfigure(
                base_url=config.api_base_url,
                api_key=config.api_key,
                timeout=config.timeout,
            )
            system_prompt = build_system_prompt(config.language)
            text = self._client.infer(
                jpeg_bytes=preprocessed.jpeg_bytes,
                prompt=config.prompt,
                system_prompt=system_prompt,
                model=config.model,
                max_tokens=config.max_tokens,
                timeout=config.timeout,
            )
            latency = float(time.monotonic() - start_time)

            compressed = CompressedImage()
            compressed.header.stamp = frame.header.stamp
            compressed.header.frame_id = frame.header.frame_id
            compressed.format = 'jpeg'
            compressed.data = preprocessed.jpeg_bytes

            result = InferenceResult()
            result.header.stamp = frame.header.stamp
            result.header.frame_id = frame.header.frame_id
            result.prompt = config.prompt
            result.language = config.language
            result.model = config.model
            result.text = text
            result.latency = latency
            result.image = compressed

            stamp_str = f'{frame.header.stamp.sec}.{frame.header.stamp.nanosec:09d}'
            with self._state_lock:
                if self._paused:
                    return
                self._has_completed_inference = True
                self._history.append(
                    HistoryEntry(
                        jpeg_bytes=preprocessed.jpeg_bytes,
                        text=text,
                        timestamp=stamp_str,
                        latency_sec=latency,
                        prompt=config.prompt,
                        language=config.language,
                        model=config.model,
                    )
                )
                self._ui_snapshot = LiveResultSnapshot(
                    jpeg_bytes=preprocessed.jpeg_bytes,
                    text=text,
                    timestamp=stamp_str,
                    latency_sec=latency,
                    status_code=PipelineStatus.ACTIVE,
                    status_detail='',
                    language=config.language,
                    model=config.model,
                    prompt=config.prompt,
                )

            self._result_pub.publish(result)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'Inference request failed: {exc}')
            with self._state_lock:
                if not self._paused:
                    self._ui_snapshot = replace(
                        self._ui_snapshot,
                        status_code=PipelineStatus.BACKEND_ERROR,
                        status_detail=str(exc),
                    )
        finally:
            with self._state_lock:
                self._in_flight = False

    def shutdown(self) -> None:
        """Release resources cleanly on node shutdown."""
        with self._pending_param_lock:
            self._shutting_down = True
            while self._pending_param_updates:
                item = self._pending_param_updates.popleft()
                item.cancelled = True
                item.result = (False, 'Node is shutting down')
                item.done.set()
        self.destroy_guard_condition(self._param_guard)
        with self._timer_lock:
            if self._timer is not None:
                self.destroy_timer(self._timer)
                self._timer = None
        self._ui_server.close()


def main(args=None) -> None:
    """Entry point for the vlm_node executable."""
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
