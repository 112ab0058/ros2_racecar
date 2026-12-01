"""Unit and integration tests for 119-language catalog, ROS controls, history, and UI."""

import io
import threading

from PIL import Image as PilImage
import pytest
from qwen3vl_interfaces.msg import InferenceResult
from qwen3vl_ros.gradio_ui import format_latency, GradioUIServer, PipelineStatus
from qwen3vl_ros.languages import (
    build_system_prompt,
    DEFAULT_LANGUAGE,
    get_dropdown_choices,
    is_supported_language,
    SUPPORTED_LANGUAGES,
    to_system_prompt_target,
    validate_language,
)
from qwen3vl_ros.vlm_node import VlmNode
from rcl_interfaces.msg import Parameter as RosParameter
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import CompressedImage
from test_support import FakeOpenAIServer, find_free_port, spin_until


def test_language_catalog_has_all_119_entries_sorted_and_formatted() -> None:
    assert DEFAULT_LANGUAGE == 'Chinese - Traditional Chinese'
    assert len(SUPPORTED_LANGUAGES) == 119

    choices = get_dropdown_choices()
    assert len(choices) == 119

    labels = [label for label, _ in choices]
    values = [value for _, value in choices]

    # Alphabetically sorted by English catalog key
    assert values == sorted(values)
    assert len(set(values)) == 119

    # Dropdown display format: <English>（<繁體中文>） with value <English>
    choice_map = dict(zip(values, labels))
    assert choice_map['English'] == 'English（英語）'
    assert choice_map['Chinese - Traditional Chinese'] == 'Chinese - Traditional Chinese（繁體中文）'
    assert choice_map['Chinese - Simplified Chinese'] == 'Chinese - Simplified Chinese（簡體中文）'
    assert choice_map['Chinese - Cantonese'] == 'Chinese - Cantonese（粵語）'
    assert choice_map['Arabic - Standard'] == 'Arabic - Standard（現代標準阿拉伯語）'
    assert choice_map["Arabic - Ta'izzi-Adeni"] == "Arabic - Ta'izzi-Adeni（塔伊茲-亞丁阿拉伯語）"
    assert choice_map['Waray (Philippines)'] == 'Waray (Philippines)（瓦瑞語）'
    assert choice_map['Norwegian Bokmål'] == 'Norwegian Bokmål（書面挪威語）'
    assert choice_map['Swahili'] == 'Swahili（史瓦希里語）'


@pytest.mark.parametrize(
    ('catalog_key', 'expected_target'),
    [
        ('Chinese - Simplified Chinese', 'Simplified Chinese'),
        ('Chinese - Traditional Chinese', 'Traditional Chinese'),
        ('Chinese - Cantonese', 'Cantonese'),
        ('Arabic - Standard', 'Standard Arabic'),
        ('Arabic - Najdi', 'Najdi Arabic'),
        ('Arabic - Levantine', 'Levantine Arabic'),
        ('Arabic - Egyptian', 'Egyptian Arabic'),
        ('Arabic - Moroccan', 'Moroccan Arabic'),
        ('Arabic - Mesopotamian', 'Mesopotamian Arabic'),
        ("Arabic - Ta'izzi-Adeni", "Ta'izzi-Adeni Arabic"),
        ('Arabic - Tunisian', 'Tunisian Arabic'),
        ('English', 'English'),
        ('Japanese', 'Japanese'),
        ('French', 'French'),
        ('Waray (Philippines)', 'Waray (Philippines)'),
        ('Norwegian Bokmål', 'Norwegian Bokmål'),
    ],
)
def test_natural_english_system_prompt_mapping(catalog_key: str, expected_target: str) -> None:
    assert is_supported_language(catalog_key) is True
    assert validate_language(catalog_key) == catalog_key
    assert to_system_prompt_target(catalog_key) == expected_target
    assert build_system_prompt(catalog_key) == f'Always respond in {expected_target}.'


@pytest.mark.parametrize(
    'bad_key',
    ['', 'Klingon', 'Traditional Chinese', 'Chinese', 'Arabic - Gulf', 'english'],
)
def test_unknown_language_key_rejected(bad_key: str) -> None:
    assert is_supported_language(bad_key) is False
    with pytest.raises(ValueError):
        validate_language(bad_key)
    with pytest.raises(ValueError):
        to_system_prompt_target(bad_key)


def _make_image_msg(sec: int, nanosec: int = 0) -> CompressedImage:
    pil_img = PilImage.new('RGB', (160, 120), color=(80, 80, 80))
    buf = io.BytesIO()
    pil_img.save(buf, format='JPEG', quality=90)
    msg = CompressedImage()
    msg.header.stamp.sec = sec
    msg.header.stamp.nanosec = nanosec
    msg.header.frame_id = 'test_cam'
    msg.format = 'jpeg'
    msg.data = buf.getvalue()
    return msg


@pytest.fixture()
def vlm_harness():
    server = FakeOpenAIServer(response_text='Scene ok.')
    port = server.start()
    if not rclpy.ok():
        rclpy.init()
    vlm_node = VlmNode(
        parameter_overrides=[
            Parameter('api_base_url', value=f'http://127.0.0.1:{port}/v1'),
            Parameter('interval', value=0.25),
            Parameter('timeout', value=2.0),
            Parameter('gradio_port', value=0),
            Parameter('history_size', value=3),
        ]
    )
    client_node = rclpy.create_node('test_controls_client')
    results: list[InferenceResult] = []
    pub = client_node.create_publisher(CompressedImage, '/camera/image/compressed', 10)
    sub = client_node.create_subscription(InferenceResult, '/qwen3vl/result', results.append, 10)
    assert spin_until(
        [vlm_node, client_node],
        lambda: pub.get_subscription_count() > 0 and sub.get_publisher_count() > 0,
        timeout_sec=5.0,
    )
    try:
        yield server, vlm_node, client_node, pub, results
    finally:
        vlm_node.shutdown()
        vlm_node.destroy_node()
        client_node.destroy_node()
        rclpy.try_shutdown()
        server.stop()


def test_parameter_validation_rejects_invalid_values(vlm_harness) -> None:
    _, vlm_node, _, _, _ = vlm_harness

    bad_interval = vlm_node.set_parameters([Parameter('interval', value=0.0)])
    assert bad_interval[0].successful is False
    bad_interval_neg = vlm_node.set_parameters([Parameter('interval', value=-1.5)])
    assert bad_interval_neg[0].successful is False
    assert vlm_node.get_parameter('interval').value == pytest.approx(0.25)

    bad_lang = vlm_node.set_parameters([Parameter('language', value='Klingon')])
    assert bad_lang[0].successful is False
    assert vlm_node.get_parameter('language').value == DEFAULT_LANGUAGE

    bad_hist = vlm_node.set_parameters([Parameter('history_size', value=0)])
    assert bad_hist[0].successful is False
    assert vlm_node.get_parameter('history_size').value == 3

    bad_img = vlm_node.set_parameters([Parameter('max_image_size', value=0)])
    assert bad_img[0].successful is False

    bad_jpeg = vlm_node.set_parameters([Parameter('jpeg_quality', value=101)])
    assert bad_jpeg[0].successful is False


def test_pause_silences_results_and_resume_continues(vlm_harness) -> None:
    server, vlm_node, client_node, pub, results = vlm_harness

    assert vlm_node.get_ui_snapshot().status_code is PipelineStatus.WAITING_FOR_FRAME

    res_pause = vlm_node.set_parameters([Parameter('paused', value=True)])
    assert res_pause[0].successful is True
    assert vlm_node.get_ui_snapshot().status_code is PipelineStatus.PAUSED

    pub.publish(_make_image_msg(sec=10))
    spin_until([vlm_node, client_node], lambda: False, timeout_sec=0.7, poll_sec=0.02)
    assert len(results) == 0
    assert len(server.requests) == 0

    res_resume = vlm_node.set_parameters([Parameter('paused', value=False)])
    assert res_resume[0].successful is True
    assert spin_until(
        [vlm_node, client_node], lambda: len(results) >= 1, timeout_sec=3.0, poll_sec=0.02
    )
    assert results[-1].header.stamp.sec == 10
    assert vlm_node.get_ui_snapshot().status_code is PipelineStatus.ACTIVE


def test_forward_only_updates_and_rolling_history_and_status(vlm_harness) -> None:
    server, vlm_node, client_node, pub, results = vlm_harness

    # Gate the first in-flight request so we can mutate prompt/language mid-flight
    server.release_in_flight.clear()
    server.response_text = 'First result.'
    pub.publish(_make_image_msg(sec=20))
    assert spin_until(
        [vlm_node, client_node],
        lambda: server.in_flight_started.is_set(),
        timeout_sec=3.0,
        poll_sec=0.02,
    )

    # Trigger another tick while busy to observe busy status
    spin_until([vlm_node, client_node], lambda: False, timeout_sec=0.35, poll_sec=0.02)
    assert vlm_node.get_ui_snapshot().status_code is PipelineStatus.BUSY

    # Mutate prompt, language, and interval while request #1 is still in flight
    res_params = vlm_node.set_parameters([
        Parameter('prompt', value='Count the objects in the room.'),
        Parameter('language', value='Arabic - Egyptian'),
        Parameter('interval', value=0.2),
    ])
    assert all(r.successful for r in res_params)

    # Release in-flight request #1; it must finish with original prompt and language
    server.release_in_flight.set()
    assert spin_until(
        [vlm_node, client_node],
        lambda: any(r.header.stamp.sec == 20 for r in results),
        timeout_sec=3.0,
        poll_sec=0.02,
    )
    first_msg = next(r for r in results if r.header.stamp.sec == 20)
    assert first_msg.language == DEFAULT_LANGUAGE
    assert 'describe' in first_msg.prompt.lower()
    assert server.requests[0]['messages'][0]['content'] == 'Always respond in Traditional Chinese.'

    # Subsequent trigger uses updated prompt & Arabic - Egyptian -> Egyptian Arabic
    server.response_text = 'Second result.'
    pub.publish(_make_image_msg(sec=21))
    assert spin_until(
        [vlm_node, client_node],
        lambda: any(
            r.header.stamp.sec == 21 and r.language == 'Arabic - Egyptian' for r in results
        ),
        timeout_sec=3.0,
        poll_sec=0.02,
    )
    second_req = server.requests[-1]
    assert second_req['messages'][0]['content'] == 'Always respond in Egyptian Arabic.'
    assert second_req['messages'][1]['content'][0]['text'] == 'Count the objects in the room.'

    # Backend error status transition
    server.status_code = 500
    pub.publish(_make_image_msg(sec=22))
    assert spin_until(
        [vlm_node, client_node],
        lambda: vlm_node.get_ui_snapshot().status_code is PipelineStatus.BACKEND_ERROR,
        timeout_sec=3.0,
        poll_sec=0.02,
    )
    assert '500' in vlm_node.get_ui_snapshot().status_detail

    # Recover and verify rolling history (max 3, newest first, historical metadata preserved)
    server.status_code = 200
    server.response_text = 'Third result.'
    vlm_node.set_parameters([Parameter('language', value='Japanese')])
    pub.publish(_make_image_msg(sec=23))
    assert spin_until(
        [vlm_node, client_node],
        lambda: any(r.header.stamp.sec == 23 for r in results),
        timeout_sec=3.0,
        poll_sec=0.02,
    )

    pub.publish(_make_image_msg(sec=24))
    assert spin_until(
        [vlm_node, client_node],
        lambda: any(r.header.stamp.sec == 24 for r in results),
        timeout_sec=3.0,
        poll_sec=0.02,
    )

    snap = vlm_node.get_ui_snapshot()
    assert isinstance(snap.latency_sec, float)
    assert snap.latency_sec > 0.0
    assert format_latency(snap.latency_sec).endswith(' s')
    assert format_latency(None) == '—'

    history = vlm_node.get_history()
    assert len(history) == 3
    # Newest first
    assert history[0].timestamp.startswith('24.')
    assert history[0].language == 'Japanese'
    assert history[0].prompt == 'Count the objects in the room.'
    assert history[0].text == 'Third result.'
    assert history[0].jpeg_bytes
    assert history[0].latency_sec > 0.0
    # Oldest retained entry still keeps its original metadata
    assert any(h.language == DEFAULT_LANGUAGE for h in history) or any(
        h.language == 'Arabic - Egyptian' for h in history
    )


def test_gradio_dropdown_configuration_and_bilingual_tab_isolation(vlm_harness) -> None:
    import gradio as gr

    server, vlm_node, client_node, pub, results = vlm_harness

    # Produce one result so history & snapshot are populated
    server.response_text = 'A desk with a monitor.'
    pub.publish(_make_image_msg(sec=50))
    assert spin_until(
        [vlm_node, client_node], lambda: len(results) >= 1, timeout_sec=3.0, poll_sec=0.02
    )

    ui = GradioUIServer(
        state_provider=vlm_node.get_ui_state,
        param_updater=vlm_node.apply_runtime_params,
        unload_callback=vlm_node.unload_model,
        port=0,
    )
    demo = ui.build_demo()

    # Verify gr.Button includes both Apply Controls and Unload Model
    buttons = [c for c in demo.blocks.values() if isinstance(c, gr.Button)]
    button_labels = {getattr(b, 'value', None) for b in buttons}
    assert '套用設定' in button_labels
    assert '卸載模型' in button_labels

    # Verify gr.Dropdown configuration in the built Blocks component tree
    dropdowns = [c for c in demo.blocks.values() if isinstance(c, gr.Dropdown)]
    assert len(dropdowns) == 1
    lang_dd = dropdowns[0]
    assert len(lang_dd.choices) == 119
    assert lang_dd.num_choices_shown == 150
    assert lang_dd.filterable is True
    assert lang_dd.allow_custom_value is False
    assert ('English（英語）', 'English') in lang_dd.choices
    assert (
        'Chinese - Traditional Chinese（繁體中文）',
        'Chinese - Traditional Chinese',
    ) in lang_dd.choices

    # Verify gr.Number for interval has no artificial >= 0.05 lower bound (Spec: interval > 0)
    numbers = [c for c in demo.blocks.values() if isinstance(c, gr.Number)]
    assert len(numbers) == 1
    assert numbers[0].minimum is None

    # Verify gr.State default UI chrome language is Traditional Chinese ('zh-TW')
    states = [c for c in demo.blocks.values() if isinstance(c, gr.State)]
    assert any(s.value == 'zh-TW' for s in states)

    # Sub-0.05 positive interval (e.g. 0.01) is accepted by Gradio controls
    synced = vlm_node.get_runtime_config()
    small_feedback, small_synced = ui.handle_apply_controls(
        interval_val=0.01,
        prompt_val=synced.prompt,
        language_val=synced.language,
        paused_val=True,
        ui_lang='zh-TW',
        synced_config=synced,
    )
    assert small_feedback == '已套用設定至 ROS 參數'
    assert vlm_node.get_parameter('interval').value == pytest.approx(0.01)

    # 1. Gradio control edits propagate to ROS parameters
    synced = small_synced
    feedback, new_synced = ui.handle_apply_controls(
        interval_val=1.5,
        prompt_val='Identify tools on the desk.',
        language_val='French',
        paused_val=True,
        ui_lang='zh-TW',
        synced_config=synced,
    )
    assert vlm_node.get_parameter('interval').value == pytest.approx(1.5)
    assert vlm_node.get_parameter('prompt').value == 'Identify tools on the desk.'
    assert vlm_node.get_parameter('language').value == 'French'
    assert vlm_node.get_parameter('paused').value is True
    assert new_synced.language == 'French'
    assert new_synced.paused is True
    assert feedback == '已套用設定至 ROS 參數'

    # Invalid Gradio edit is rejected cleanly without mutating ROS params
    bad_feedback, kept_synced = ui.handle_apply_controls(
        interval_val=-2.0,
        prompt_val='Should not apply.',
        language_val='French',
        paused_val=True,
        ui_lang='en',
        synced_config=new_synced,
    )
    assert vlm_node.get_parameter('interval').value == pytest.approx(1.5)
    assert vlm_node.get_parameter('prompt').value == 'Identify tools on the desk.'
    assert kept_synced == new_synced
    assert bad_feedback  # Non-empty error feedback

    # 2. External ROS param set reflects on timer tick ONLY for changed fields
    res_ext = vlm_node.set_parameters([Parameter('prompt', value='External CLI prompt')])
    assert res_ext[0].successful
    tick_updates = ui.handle_timer_tick(ui_lang='zh-TW', synced_config=kept_synced)
    # Prompt changed -> value updated; interval/language/paused unchanged -> no value clobber
    assert tick_updates['prompt'].get('value') == 'External CLI prompt'
    assert 'value' not in tick_updates['interval']
    assert 'value' not in tick_updates['language']
    assert 'value' not in tick_updates['paused']
    assert tick_updates['synced_config'].prompt == 'External CLI prompt'
    # History HTML renders newest-first result with timestamp, latency, and thumbnail
    history_html = tick_updates['history_html']['value']
    assert 'data:image/jpeg;base64,' in history_html
    assert 'A desk with a monitor.' in history_html
    assert '50.' in history_html

    # 3. Per-tab UI language switch (zh-TW <-> en) is strictly frontend-only
    reqs_before = len(server.requests)
    params_before = vlm_node.get_runtime_config()

    en_updates = ui.handle_ui_lang_switch('en')
    assert en_updates['ui_lang'] == 'en'
    assert 'Active' in en_updates['status_label'] or 'Status' in en_updates['status_label']
    assert 'Paused' in en_updates['status_value']
    assert en_updates['unload_btn_label'] == 'Unload Model'

    zh_updates = ui.handle_ui_lang_switch('zh-TW')
    assert zh_updates['ui_lang'] == 'zh-TW'
    assert '已暫停' in zh_updates['status_value']
    assert zh_updates['unload_btn_label'] == '卸載模型'

    # Confirm ROS parameters and outbound requests were untouched by UI language switching
    assert vlm_node.get_runtime_config() == params_before
    assert len(server.requests) == reqs_before


def test_corrupted_compressed_image_sets_backend_error_and_recovers(vlm_harness) -> None:
    server, vlm_node, client_node, pub, results = vlm_harness

    bad_msg = CompressedImage()
    bad_msg.header.stamp.sec = 70
    bad_msg.header.frame_id = 'test_cam'
    bad_msg.format = 'jpeg'
    bad_msg.data = b'not-valid-jpeg-bytes'
    pub.publish(bad_msg)

    assert spin_until(
        [vlm_node, client_node],
        lambda: vlm_node.get_ui_snapshot().status_code is PipelineStatus.BACKEND_ERROR,
        timeout_sec=3.0,
        poll_sec=0.02,
    )
    assert len(results) == 0
    assert len(server.requests) == 0

    pub.publish(_make_image_msg(sec=71))
    assert spin_until(
        [vlm_node, client_node],
        lambda: any(r.header.stamp.sec == 71 for r in results),
        timeout_sec=3.0,
        poll_sec=0.02,
    )
    assert vlm_node.get_ui_snapshot().status_code is PipelineStatus.ACTIVE


def test_pause_does_not_unload_and_unload_model_workflow(vlm_harness) -> None:
    server, vlm_node, _client_node, _pub, _results = vlm_harness
    ui = GradioUIServer(
        state_provider=vlm_node.get_ui_state,
        param_updater=vlm_node.apply_runtime_params,
        unload_callback=vlm_node.unload_model,
        port=0,
    )
    executor = SingleThreadedExecutor()
    executor.add_node(vlm_node)
    ros_thread = threading.Thread(target=executor.spin, daemon=True)
    ros_thread.start()

    try:
        # 1. Pure pause via checkbox or ROS parameter must NOT trigger /api/generate
        synced = vlm_node.get_runtime_config()
        assert synced.paused is False
        pause_feedback, synced = ui.handle_paused_change(True, 'zh-TW', synced)
        assert pause_feedback == '已套用設定至 ROS 參數'
        assert vlm_node.get_parameter('paused').value is True
        assert len(server.unload_requests) == 0

        assert vlm_node.set_parameters([Parameter('paused', value=False)])[0].successful
        assert vlm_node.set_parameters([Parameter('paused', value=True)])[0].successful
        assert len(server.unload_requests) == 0

        # 2. Clicking Unload Model while paused=False pauses first, then sends keep_alive: 0
        assert vlm_node.set_parameters([Parameter('paused', value=False)])[0].successful
        synced = vlm_node.get_runtime_config()
        paused_upd, feedback, synced_after = ui.handle_unload_model('zh-TW', synced)
        assert vlm_node.get_parameter('paused').value is True
        assert paused_upd.get('value') is True
        assert synced_after is not None and synced_after.paused is True
        assert feedback == '已暫停推論並從 Ollama 卸載模型'
        assert len(server.unload_requests) == 1
        assert server.unload_requests[0] == {
            'model': 'qwen3-vl:2b-instruct-q8_0',
            'keep_alive': 0,
        }

        # English success message
        server.reset()
        assert vlm_node.set_parameters([Parameter('paused', value=False)])[0].successful
        paused_upd_en, feedback_en, synced_en = ui.handle_unload_model(
            'en', vlm_node.get_runtime_config()
        )
        assert vlm_node.get_parameter('paused').value is True
        assert paused_upd_en.get('value') is True
        assert synced_en is not None and synced_en.paused is True
        assert feedback_en == 'Paused inference and unloaded model from Ollama'
        assert len(server.unload_requests) == 1

        # 3. HTTP 500 from /api/generate keeps paused=True and reports localized failure
        server.reset(unload_status_code=500)
        assert vlm_node.set_parameters([Parameter('paused', value=False)])[0].successful
        paused_err, feedback_err, synced_err = ui.handle_unload_model(
            'en', vlm_node.get_runtime_config()
        )
        assert vlm_node.get_parameter('paused').value is True
        assert paused_err.get('value') is True
        assert synced_err is not None and synced_err.paused is True
        assert feedback_err.startswith('Paused inference, but model unload failed:')

        # 4. Unreachable port keeps paused=True, does not crash, reports zh-TW failure
        dead_port = find_free_port()
        assert vlm_node.set_parameters([
            Parameter('api_base_url', value=f'http://127.0.0.1:{dead_port}/v1'),
            Parameter('paused', value=False),
        ])[0].successful
        paused_conn, feedback_conn, synced_conn = ui.handle_unload_model(
            'zh-TW', vlm_node.get_runtime_config()
        )
        assert vlm_node.get_parameter('paused').value is True
        assert paused_conn.get('value') is True
        assert synced_conn is not None and synced_conn.paused is True
        assert feedback_conn.startswith('已暫停推論，但卸載模型失敗：')
    finally:
        executor.shutdown()
        ros_thread.join(timeout=2.0)


def test_apply_runtime_params_and_ros_param_set_reschedule_timer_on_ros_thread(
    monkeypatch,
) -> None:
    server = FakeOpenAIServer(response_text='Scene ok.')
    port = server.start()
    if not rclpy.ok():
        rclpy.init()

    vlm_node = VlmNode(
        parameter_overrides=[
            Parameter('api_base_url', value=f'http://127.0.0.1:{port}/v1'),
            Parameter('interval', value=10.0),
            Parameter('paused', value=True),
            Parameter('timeout', value=2.0),
            Parameter('gradio_port', value=0),
        ]
    )
    client_node = rclpy.create_node('test_threadsafe_param_client')
    results: list[InferenceResult] = []
    pub = client_node.create_publisher(CompressedImage, '/camera/image/compressed', 10)
    sub = client_node.create_subscription(InferenceResult, '/qwen3vl/result', results.append, 10)
    set_cli = client_node.create_client(SetParameters, '/vlm_node/set_parameters')

    timer_ops: list[tuple[str, int]] = []
    ops_lock = threading.Lock()
    orig_create_timer = vlm_node.create_timer
    orig_destroy_timer = vlm_node.destroy_timer

    def tracked_create_timer(*args, **kwargs):
        with ops_lock:
            timer_ops.append(('create', threading.get_ident()))
        return orig_create_timer(*args, **kwargs)

    def tracked_destroy_timer(*args, **kwargs):
        with ops_lock:
            timer_ops.append(('destroy', threading.get_ident()))
        return orig_destroy_timer(*args, **kwargs)

    monkeypatch.setattr(vlm_node, 'create_timer', tracked_create_timer)
    monkeypatch.setattr(vlm_node, 'destroy_timer', tracked_destroy_timer)

    executor = SingleThreadedExecutor()
    executor.add_node(vlm_node)
    ros_thread = threading.Thread(target=executor.spin, daemon=True)
    ros_thread.start()
    ros_tid = ros_thread.ident

    try:
        assert spin_until(
            [client_node],
            lambda: (
                pub.get_subscription_count() > 0
                and sub.get_publisher_count() > 0
                and set_cli.service_is_ready()
            ),
            timeout_sec=5.0,
            poll_sec=0.02,
        )

        # Publish a frame while paused with 10s interval
        pub.publish(_make_image_msg(sec=60))
        spin_until([client_node], lambda: False, timeout_sec=0.2, poll_sec=0.02)
        assert len(results) == 0

        # 1. Gradio-style worker thread calls apply_runtime_params -> must run on ros_tid
        worker_outcome: list[tuple[bool, str, int]] = []

        def worker_call() -> None:
            ok, reason = vlm_node.apply_runtime_params({'paused': False, 'interval': 0.12})
            worker_outcome.append((ok, reason, threading.get_ident()))

        worker = threading.Thread(target=worker_call, daemon=True)
        worker.start()
        worker.join(timeout=5.0)
        assert len(worker_outcome) == 1
        ok, reason, worker_tid = worker_outcome[0]
        assert ok is True, reason
        assert worker_tid != ros_tid

        with ops_lock:
            ops_after_gradio = list(timer_ops)
        assert any(op == 'create' and tid == ros_tid for op, tid in ops_after_gradio)
        assert all(tid == ros_tid for _op, tid in ops_after_gradio)

        # Timer rescheduled to 0.12s (not 10.0s), so result arrives promptly
        assert spin_until([client_node], lambda: len(results) >= 1, timeout_sec=2.0, poll_sec=0.02)
        assert results[-1].header.stamp.sec == 60

        # 2. ROS SetParameters service (ros2 param set path) also reschedules on ros_tid
        timer_ops_before_svc = len(timer_ops)
        req = SetParameters.Request(
            parameters=[
                RosParameter(
                    name='interval',
                    value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=0.08),
                )
            ]
        )
        future = set_cli.call_async(req)
        assert spin_until([client_node], future.done, timeout_sec=5.0, poll_sec=0.02)
        assert future.result().results[0].successful is True

        with ops_lock:
            ops_after_svc = timer_ops[timer_ops_before_svc:]
        assert any(op == 'destroy' and tid == ros_tid for op, tid in ops_after_svc)
        assert any(op == 'create' and tid == ros_tid for op, tid in ops_after_svc)
        assert all(tid == ros_tid for _op, tid in ops_after_svc)

        pub.publish(_make_image_msg(sec=61))
        assert spin_until(
            [client_node],
            lambda: any(r.header.stamp.sec == 61 for r in results),
            timeout_sec=2.0,
            poll_sec=0.02,
        )
    finally:
        executor.shutdown()
        ros_thread.join(timeout=2.0)
        vlm_node.shutdown()
        vlm_node.destroy_node()
        client_node.destroy_node()
        rclpy.try_shutdown()
        server.stop()
