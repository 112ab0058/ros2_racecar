"""Single-process Gradio 6 live result viewer, controls, and bilingual UI."""

import base64
from collections.abc import Callable
from dataclasses import dataclass, field, replace
from enum import Enum
import html
import io
from typing import Any

import gradio as gr
from PIL import Image as PilImage

from qwen3vl_ros.languages import DEFAULT_LANGUAGE, get_dropdown_choices

DEFAULT_UI_LANG = 'zh-TW'

_UI_STRINGS: dict[str, dict[str, str]] = {
    'zh-TW': {
        'title': 'Qwen3-VL ROS 2 即時視覺語言監控',
        'header': '## Qwen3-VL ROS 2 即時視覺語言監控',
        'ui_lang_label': '介面語言（僅影響本分頁）',
        'status_label': '系統狀態',
        'latest_header': '### 最新推論結果',
        'image_label': '最新推論影像',
        'text_label': '模型描述輸出',
        'timestamp_label': '影像時間戳記',
        'latency_label': '推論延遲',
        'result_lang_label': '推論輸出語言',
        'model_label': '使用模型',
        'controls_header': '### 推論控制參數',
        'interval_label': '推論間隔（秒）',
        'prompt_label': '英文任務提示詞',
        'language_label': '輸出語言（119 種語言，可輸入英文或繁體中文搜尋）',
        'paused_label': '暫停推論',
        'apply_btn': '套用設定',
        'unload_btn': '卸載模型',
        'feedback_label': '設定狀態',
        'applied_ok': '已套用設定至 ROS 參數',
        'unloaded_ok': '已暫停推論並從 Ollama 卸載模型',
        'unload_failed': '已暫停推論，但卸載模型失敗：{reason}',
        'invalid_param': '參數錯誤：{reason}',
        'history_header': '### 近期推論紀錄（最新在前）',
        'history_empty': '尚無推論歷史紀錄。',
        'hist_timestamp': '時間戳記',
        'hist_latency': '推論延遲',
        'hist_language': '輸出語言',
        'hist_prompt': '提示詞',
        'status_waiting_for_frame': '等待攝影機影像中',
        'status_active': '運行中',
        'status_paused': '已暫停',
        'status_busy': '推論忙碌中（略過本次排程）',
        'status_backend_error': '後端推論錯誤：{detail}',
    },
    'en': {
        'title': 'Qwen3-VL ROS 2 Live Monitor',
        'header': '## Qwen3-VL ROS 2 Live Monitor',
        'ui_lang_label': 'UI Language (This Tab Only)',
        'status_label': 'Pipeline Status',
        'latest_header': '### Latest Inference Result',
        'image_label': 'Latest Inferred Frame',
        'text_label': 'Generated Description',
        'timestamp_label': 'Frame Timestamp',
        'latency_label': 'Inference Latency',
        'result_lang_label': 'Output Language',
        'model_label': 'Model',
        'controls_header': '### Runtime Controls',
        'interval_label': 'Inference Interval (s)',
        'prompt_label': 'Task Prompt (English)',
        'language_label': (
            'Output Language (119 languages, type English or Traditional Chinese to filter)'
        ),
        'paused_label': 'Pause Inference',
        'apply_btn': 'Apply Controls',
        'unload_btn': 'Unload Model',
        'feedback_label': 'Control Feedback',
        'applied_ok': 'Applied settings to ROS parameters',
        'unloaded_ok': 'Paused inference and unloaded model from Ollama',
        'unload_failed': 'Paused inference, but model unload failed: {reason}',
        'invalid_param': 'Invalid parameter: {reason}',
        'history_header': '### Session History (Newest First)',
        'history_empty': 'No inference history yet.',
        'hist_timestamp': 'Timestamp',
        'hist_latency': 'Latency',
        'hist_language': 'Language',
        'hist_prompt': 'Prompt',
        'status_waiting_for_frame': 'Waiting for first camera frame',
        'status_active': 'Active',
        'status_paused': 'Paused',
        'status_busy': 'Busy (skipped tick)',
        'status_backend_error': 'Backend error: {detail}',
    },
}


class PipelineStatus(str, Enum):
    """Structured pipeline execution status for live UI reporting."""

    WAITING_FOR_FRAME = 'waiting_for_frame'
    ACTIVE = 'active'
    PAUSED = 'paused'
    BUSY = 'busy'
    BACKEND_ERROR = 'backend_error'


_CONTROL_FIELDS = ('interval', 'prompt', 'language', 'paused')
_POLL_RESULT_KEYS = (
    'image',
    'text',
    'timestamp',
    'latency',
    'result_lang',
    'model',
    'status',
    'history_html',
    *_CONTROL_FIELDS,
    'synced_config',
)


@dataclass(frozen=True)
class LiveResultSnapshot:
    """Thread-safe snapshot of the latest VLM inference result and pipeline status."""

    jpeg_bytes: bytes | None = None
    text: str = ''
    timestamp: str = '—'
    latency_sec: float | None = None
    status_code: PipelineStatus = PipelineStatus.WAITING_FOR_FRAME
    status_detail: str = ''
    language: str = DEFAULT_LANGUAGE
    model: str = ''
    prompt: str = ''


@dataclass(frozen=True)
class HistoryEntry:
    """Immutable record of a completed inference in the rolling session history."""

    jpeg_bytes: bytes
    text: str
    timestamp: str
    latency_sec: float
    prompt: str
    language: str
    model: str


@dataclass(frozen=True)
class RuntimeConfig:
    """Authoritative ROS 2 parameter values mirrored by the Gradio controls."""

    interval: float = 5.0
    prompt: str = ''
    language: str = DEFAULT_LANGUAGE
    paused: bool = False
    history_size: int = 50
    model: str = 'qwen3-vl:2b-instruct-q8_0'


@dataclass(frozen=True)
class UiState:
    """Combined thread-safe state passed from VlmNode to GradioUIServer."""

    snapshot: LiveResultSnapshot = field(default_factory=LiveResultSnapshot)
    history: tuple[HistoryEntry, ...] = ()
    config: RuntimeConfig = field(default_factory=RuntimeConfig)


def _normalize_ui_lang(ui_lang: str | None) -> str:
    return ui_lang if ui_lang in _UI_STRINGS else DEFAULT_UI_LANG


def format_latency(latency_sec: float | None) -> str:
    """Format an optional inference duration in seconds for UI display."""
    if latency_sec is None:
        return '—'
    return f'{latency_sec:.3f} s'


def format_status_text(snapshot: LiveResultSnapshot, ui_lang: str) -> str:
    """Render localized pipeline status string from structured status_code and detail."""
    strings = _UI_STRINGS[_normalize_ui_lang(ui_lang)]
    status_value = (
        snapshot.status_code.value
        if isinstance(snapshot.status_code, PipelineStatus)
        else str(snapshot.status_code)
    )
    template = strings.get(f'status_{status_value}', status_value)
    if status_value == PipelineStatus.BACKEND_ERROR.value:
        return template.format(detail=snapshot.status_detail or 'unknown')
    return template


def render_history_html(history: tuple[HistoryEntry, ...], ui_lang: str) -> str:
    """Render newest-first rolling session history as clean, escaped HTML cards."""
    strings = _UI_STRINGS[_normalize_ui_lang(ui_lang)]
    if not history:
        empty_msg = html.escape(strings['history_empty'])
        return f'<div style="padding:12px;color:#666;">{empty_msg}</div>'

    cards: list[str] = []
    for entry in history:
        b64 = base64.b64encode(entry.jpeg_bytes).decode('ascii')
        escaped_text = html.escape(entry.text)
        escaped_ts = html.escape(entry.timestamp)
        escaped_lang = html.escape(entry.language)
        escaped_prompt = html.escape(entry.prompt)
        latency_str = format_latency(entry.latency_sec)
        cards.append(
            '<div style="display:flex;gap:12px;align-items:flex-start;'
            'border:1px solid #d0d7de;border-radius:8px;padding:10px;margin-bottom:8px;">'
            f'<img src="data:image/jpeg;base64,{b64}" '
            'style="width:160px;height:auto;border-radius:4px;'
            'object-fit:contain;flex-shrink:0;" />'
            '<div style="flex:1;min-width:0;">'
            '<div style="font-size:14px;margin-bottom:6px;white-space:pre-wrap;">'
            f'{escaped_text}</div>'
            '<div style="font-size:12px;color:#57606a;">'
            f'<strong>{html.escape(strings["hist_timestamp"])}:</strong> {escaped_ts} | '
            f'<strong>{html.escape(strings["hist_latency"])}:</strong> {latency_str} | '
            f'<strong>{html.escape(strings["hist_language"])}:</strong> {escaped_lang}'
            '</div>'
            '<div style="font-size:12px;color:#57606a;margin-top:2px;">'
            f'<strong>{html.escape(strings["hist_prompt"])}:</strong> {escaped_prompt}'
            '</div>'
            '</div>'
            '</div>'
        )
    return '<div style="max-height:520px;overflow-y:auto;">' + ''.join(cards) + '</div>'


class GradioUIServer:
    """Manages the Gradio Blocks server lifecycle alongside rclpy."""

    def __init__(
        self,
        state_provider: Callable[[], UiState],
        param_updater: Callable[[dict[str, Any]], tuple[bool, str]] | None = None,
        unload_callback: Callable[[], tuple[bool, str]] | None = None,
        port: int = 7860,
    ) -> None:
        self._state_provider = state_provider
        self._param_updater = param_updater
        self._unload_callback = unload_callback
        self._port = port
        self._demo: gr.Blocks | None = None

    def _decode_image(self, jpeg_bytes: bytes | None) -> PilImage.Image | None:
        if not jpeg_bytes:
            return None
        return PilImage.open(io.BytesIO(jpeg_bytes)).copy()

    def _build_poll_payload(
        self,
        ui_lang: str,
        synced_config: RuntimeConfig | None,
        *,
        force_controls: bool,
    ) -> dict[str, Any]:
        lang = _normalize_ui_lang(ui_lang)
        state = self._state_provider()
        snap = state.snapshot
        cfg = state.config
        prev = synced_config

        payload: dict[str, Any] = {
            'image': self._decode_image(snap.jpeg_bytes),
            'text': snap.text,
            'timestamp': snap.timestamp,
            'latency': format_latency(snap.latency_sec),
            'result_lang': snap.language,
            'model': snap.model or cfg.model,
            'status': format_status_text(snap, lang),
            'history_html': gr.update(value=render_history_html(state.history, lang)),
            'synced_config': cfg,
        }
        for field_name in _CONTROL_FIELDS:
            changed = (
                force_controls
                or prev is None
                or getattr(cfg, field_name) != getattr(prev, field_name)
            )
            payload[field_name] = (
                gr.update(value=getattr(cfg, field_name)) if changed else gr.update()
            )
        return payload

    def handle_load(self, ui_lang: str = DEFAULT_UI_LANG) -> dict[str, Any]:
        """Return initial values for all UI components and per-tab synced state."""
        return self._build_poll_payload(ui_lang, None, force_controls=True)

    def handle_timer_tick(
        self,
        ui_lang: str,
        synced_config: RuntimeConfig | None,
    ) -> dict[str, Any]:
        """Refresh live display and sync controls only where ROS config diverged."""
        return self._build_poll_payload(ui_lang, synced_config, force_controls=False)

    def _apply_updates(
        self,
        updates: dict[str, Any],
        ui_lang: str,
        synced_config: RuntimeConfig | None,
    ) -> tuple[str, RuntimeConfig | None]:
        lang = _normalize_ui_lang(ui_lang)
        strings = _UI_STRINGS[lang]
        if self._param_updater is None:
            return '', synced_config

        ok, reason = self._param_updater(updates)
        if not ok:
            return strings['invalid_param'].format(reason=reason), synced_config

        base = synced_config or self._state_provider().config
        updated = replace(
            base,
            **{k: v for k, v in updates.items() if hasattr(base, k)},
        )
        return strings['applied_ok'], updated

    def handle_apply_controls(
        self,
        interval_val: Any,
        prompt_val: Any,
        language_val: Any,
        paused_val: Any,
        ui_lang: str,
        synced_config: RuntimeConfig | None,
    ) -> tuple[str, RuntimeConfig | None]:
        """Apply all interactive control values through the ROS parameter updater."""
        if interval_val is None:
            strings = _UI_STRINGS[_normalize_ui_lang(ui_lang)]
            return strings['invalid_param'].format(reason='interval is required'), synced_config
        return self._apply_updates(
            {
                'interval': float(interval_val),
                'prompt': '' if prompt_val is None else str(prompt_val),
                'language': '' if language_val is None else str(language_val),
                'paused': bool(paused_val),
            },
            ui_lang,
            synced_config,
        )

    def handle_language_change(
        self,
        language_val: Any,
        ui_lang: str,
        synced_config: RuntimeConfig | None,
    ) -> tuple[str, RuntimeConfig | None]:
        """Apply an immediate output language selection change."""
        return self._apply_updates(
            {'language': '' if language_val is None else str(language_val)},
            ui_lang,
            synced_config,
        )

    def handle_paused_change(
        self,
        paused_val: Any,
        ui_lang: str,
        synced_config: RuntimeConfig | None,
    ) -> tuple[str, RuntimeConfig | None]:
        """Apply an immediate pause/resume toggle change."""
        return self._apply_updates(
            {'paused': bool(paused_val)},
            ui_lang,
            synced_config,
        )

    def handle_unload_model(
        self,
        ui_lang: str,
        synced_config: RuntimeConfig | None,
    ) -> tuple[Any, str, RuntimeConfig | None]:
        """Pause inference and request Ollama to unload the active model."""
        lang = _normalize_ui_lang(ui_lang)
        strings = _UI_STRINGS[lang]
        if self._unload_callback is None:
            return gr.update(), '', synced_config

        ok, reason = self._unload_callback()
        state = self._state_provider()
        base = synced_config or state.config
        actual_paused = state.config.paused
        updated_synced = replace(base, paused=actual_paused)
        if ok:
            return gr.update(value=actual_paused), strings['unloaded_ok'], updated_synced
        if not actual_paused:
            return (
                gr.update(value=actual_paused),
                strings['invalid_param'].format(reason=reason),
                updated_synced,
            )
        return (
            gr.update(value=actual_paused),
            strings['unload_failed'].format(reason=reason),
            updated_synced,
        )

    def handle_ui_lang_switch(self, new_ui_lang: str) -> dict[str, Any]:
        """Localize all UI chrome for the calling browser tab only."""
        lang = _normalize_ui_lang(new_ui_lang)
        strings = _UI_STRINGS[lang]
        state = self._state_provider()
        return {
            'ui_lang': lang,
            'header_md': strings['header'],
            'latest_md': strings['latest_header'],
            'controls_md': strings['controls_header'],
            'history_md': strings['history_header'],
            'ui_lang_label': strings['ui_lang_label'],
            'status_label': strings['status_label'],
            'status_value': format_status_text(state.snapshot, lang),
            'image_label': strings['image_label'],
            'text_label': strings['text_label'],
            'timestamp_label': strings['timestamp_label'],
            'latency_label': strings['latency_label'],
            'result_lang_label': strings['result_lang_label'],
            'model_label': strings['model_label'],
            'interval_label': strings['interval_label'],
            'prompt_label': strings['prompt_label'],
            'language_label': strings['language_label'],
            'paused_label': strings['paused_label'],
            'apply_btn_label': strings['apply_btn'],
            'unload_btn_label': strings['unload_btn'],
            'feedback_label': strings['feedback_label'],
            'history_html': render_history_html(state.history, lang),
        }

    def build_demo(self) -> gr.Blocks:
        """Construct the Gradio Blocks UI tree and wire bidirectional events."""
        init_strings = _UI_STRINGS[DEFAULT_UI_LANG]
        initial_state = self._state_provider()
        initial_cfg = initial_state.config
        dropdown_choices = get_dropdown_choices()

        with gr.Blocks(title=init_strings['title']) as demo:
            ui_lang_state = gr.State(DEFAULT_UI_LANG)
            synced_config_state = gr.State(None)

            with gr.Row():
                header_md = gr.Markdown(init_strings['header'])
                ui_lang_radio = gr.Radio(
                    choices=[('繁體中文', 'zh-TW'), ('English', 'en')],
                    value=DEFAULT_UI_LANG,
                    label=init_strings['ui_lang_label'],
                    interactive=True,
                )

            status_box = gr.Textbox(
                label=init_strings['status_label'],
                value=format_status_text(initial_state.snapshot, DEFAULT_UI_LANG),
                interactive=False,
            )

            controls_md = gr.Markdown(init_strings['controls_header'])
            with gr.Row():
                interval_num = gr.Number(
                    label=init_strings['interval_label'],
                    value=initial_cfg.interval,
                    step=0.5,
                    interactive=True,
                )
                language_dd = gr.Dropdown(
                    choices=dropdown_choices,
                    value=initial_cfg.language,
                    label=init_strings['language_label'],
                    num_choices_shown=150,
                    filterable=True,
                    allow_custom_value=False,
                    interactive=True,
                )
                paused_chk = gr.Checkbox(
                    label=init_strings['paused_label'],
                    value=initial_cfg.paused,
                    interactive=True,
                )

            prompt_box = gr.Textbox(
                label=init_strings['prompt_label'],
                value=initial_cfg.prompt,
                lines=2,
                interactive=True,
            )
            with gr.Row():
                apply_btn = gr.Button(init_strings['apply_btn'], variant='primary')
                unload_btn = gr.Button(init_strings['unload_btn'], variant='secondary')
                feedback_box = gr.Textbox(
                    label=init_strings['feedback_label'],
                    value='',
                    interactive=False,
                )

            latest_md = gr.Markdown(init_strings['latest_header'])
            with gr.Row():
                image_view = gr.Image(
                    label=init_strings['image_label'],
                    type='pil',
                    interactive=False,
                )
                with gr.Column():
                    text_box = gr.Textbox(
                        label=init_strings['text_label'],
                        lines=5,
                        interactive=False,
                    )
                    with gr.Row():
                        timestamp_box = gr.Textbox(
                            label=init_strings['timestamp_label'],
                            interactive=False,
                        )
                        latency_box = gr.Textbox(
                            label=init_strings['latency_label'],
                            interactive=False,
                        )
                    with gr.Row():
                        result_lang_box = gr.Textbox(
                            label=init_strings['result_lang_label'],
                            interactive=False,
                        )
                        model_box = gr.Textbox(
                            label=init_strings['model_label'],
                            interactive=False,
                        )

            history_md = gr.Markdown(init_strings['history_header'])
            history_html = gr.HTML(
                value=render_history_html(initial_state.history, DEFAULT_UI_LANG),
            )

            poll_outputs = [
                image_view,
                text_box,
                timestamp_box,
                latency_box,
                result_lang_box,
                model_box,
                status_box,
                history_html,
                interval_num,
                prompt_box,
                language_dd,
                paused_chk,
                synced_config_state,
            ]

            def _pack_poll_outputs(res: dict[str, Any]) -> tuple[Any, ...]:
                return tuple(res[key] for key in _POLL_RESULT_KEYS)

            def _on_load(ui_lang: str) -> tuple[Any, ...]:
                return _pack_poll_outputs(self.handle_load(ui_lang))

            def _on_tick(ui_lang: str, synced: RuntimeConfig | None) -> tuple[Any, ...]:
                return _pack_poll_outputs(self.handle_timer_tick(ui_lang, synced))

            def _on_ui_lang(new_lang: str) -> tuple[Any, ...]:
                res = self.handle_ui_lang_switch(new_lang)
                return (
                    res['ui_lang'],
                    gr.update(value=res['header_md']),
                    gr.update(value=res['latest_md']),
                    gr.update(value=res['controls_md']),
                    gr.update(value=res['history_md']),
                    gr.update(label=res['ui_lang_label']),
                    gr.update(label=res['status_label'], value=res['status_value']),
                    gr.update(label=res['image_label']),
                    gr.update(label=res['text_label']),
                    gr.update(label=res['timestamp_label']),
                    gr.update(label=res['latency_label']),
                    gr.update(label=res['result_lang_label']),
                    gr.update(label=res['model_label']),
                    gr.update(label=res['interval_label']),
                    gr.update(label=res['prompt_label']),
                    gr.update(label=res['language_label']),
                    gr.update(label=res['paused_label']),
                    gr.update(value=res['apply_btn_label']),
                    gr.update(value=res['unload_btn_label']),
                    gr.update(label=res['feedback_label'], value=''),
                    gr.update(value=res['history_html']),
                )

            timer = gr.Timer(value=1.0)
            demo.load(fn=_on_load, inputs=[ui_lang_state], outputs=poll_outputs)
            timer.tick(
                fn=_on_tick,
                inputs=[ui_lang_state, synced_config_state],
                outputs=poll_outputs,
            )

            control_inputs = [
                interval_num,
                prompt_box,
                language_dd,
                paused_chk,
                ui_lang_state,
                synced_config_state,
            ]
            control_outputs = [feedback_box, synced_config_state]

            apply_btn.click(
                fn=self.handle_apply_controls,
                inputs=control_inputs,
                outputs=control_outputs,
            )
            unload_btn.click(
                fn=self.handle_unload_model,
                inputs=[ui_lang_state, synced_config_state],
                outputs=[paused_chk, feedback_box, synced_config_state],
            )
            prompt_box.submit(
                fn=self.handle_apply_controls,
                inputs=control_inputs,
                outputs=control_outputs,
            )
            interval_num.submit(
                fn=self.handle_apply_controls,
                inputs=control_inputs,
                outputs=control_outputs,
            )
            language_dd.input(
                fn=self.handle_language_change,
                inputs=[language_dd, ui_lang_state, synced_config_state],
                outputs=control_outputs,
            )
            paused_chk.input(
                fn=self.handle_paused_change,
                inputs=[paused_chk, ui_lang_state, synced_config_state],
                outputs=control_outputs,
            )
            ui_lang_radio.input(
                fn=_on_ui_lang,
                inputs=[ui_lang_radio],
                outputs=[
                    ui_lang_state,
                    header_md,
                    latest_md,
                    controls_md,
                    history_md,
                    ui_lang_radio,
                    status_box,
                    image_view,
                    text_box,
                    timestamp_box,
                    latency_box,
                    result_lang_box,
                    model_box,
                    interval_num,
                    prompt_box,
                    language_dd,
                    paused_chk,
                    apply_btn,
                    unload_btn,
                    feedback_box,
                    history_html,
                ],
            )

        return demo

    def start(self) -> None:
        """Build and launch the Gradio interface without blocking the ROS spin thread."""
        if self._port <= 0 or self._demo is not None:
            return

        demo = self.build_demo()
        self._demo = demo
        demo.launch(
            server_name='0.0.0.0',
            server_port=self._port,
            prevent_thread_lock=True,
            quiet=True,
        )

    def close(self) -> None:
        """Shut down the Gradio server cleanly."""
        if self._demo is not None:
            self._demo.close()
            self._demo = None
