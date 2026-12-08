"""Unit/HTTP-seam tests for r550_vlm.openai_client."""

import base64
import io

from PIL import Image as PilImage

from r550_vlm.openai_client import infer_image, unload_model
from test_support import FakeOpenAIServer, find_free_port


def _sample_jpeg_bytes() -> bytes:
    img = PilImage.new('RGB', (160, 120), color=(30, 160, 90))
    buf = io.BytesIO()
    img.save(buf, format='JPEG', quality=85)
    return buf.getvalue()


def test_infer_image_posts_openai_chat_completions_contract() -> None:
    server = FakeOpenAIServer(response_text='軌道前方有紅色障礙物。')
    port = server.start()
    try:
        jpeg_bytes = _sample_jpeg_bytes()
        text = infer_image(
            jpeg_bytes=jpeg_bytes,
            prompt='Describe the track.',
            system_prompt='Always respond in Traditional Chinese.',
            api_base_url=f'http://127.0.0.1:{port}/v1',
            api_key='ollama',
            model='qwen3-vl:2b-instruct-q8_0',
            max_tokens=128,
            timeout_sec=5.0,
        )
        assert text == '軌道前方有紅色障礙物。'
        assert len(server.requests) == 1
        req = server.requests[0]
        assert req['model'] == 'qwen3-vl:2b-instruct-q8_0'
        assert req['max_tokens'] == 128
        assert req['messages'][0] == {
            'role': 'system',
            'content': 'Always respond in Traditional Chinese.',
        }
        user_parts = req['messages'][1]['content']
        assert user_parts[0] == {'type': 'text', 'text': 'Describe the track.'}
        data_url = user_parts[1]['image_url']['url']
        assert data_url.startswith('data:image/jpeg;base64,')
        assert base64.b64decode(data_url.split(',', 1)[1]) == jpeg_bytes
    finally:
        server.stop()


def test_unload_model_strips_v1_and_sends_keep_alive_zero() -> None:
    server = FakeOpenAIServer()
    port = server.start()
    try:
        ok, msg = unload_model(
            api_base_url=f'http://127.0.0.1:{port}/proxy/v1/',
            model='qwen3-vl:2b-instruct-q8_0',
            timeout=3.0,
        )
        assert ok is True
        assert msg
        assert server.unload_paths == ['/proxy/api/generate']
        assert server.unload_requests == [
            {'model': 'qwen3-vl:2b-instruct-q8_0', 'keep_alive': 0}
        ]
    finally:
        server.stop()


def test_unload_model_handles_offline_or_non_ollama_without_crashing() -> None:
    # 1. Offline closed port
    closed_port = find_free_port()
    ok_offline, msg_offline = unload_model(
        api_base_url=f'http://127.0.0.1:{closed_port}/v1',
        model='qwen3-vl:2b-instruct-q8_0',
        timeout=1.0,
    )
    assert ok_offline is False
    assert msg_offline

    # 2. Non-Ollama backend (returns HTTP 404 on /api/generate)
    server = FakeOpenAIServer()
    server.unload_status_code = 404
    port = server.start()
    try:
        ok_404, msg_404 = unload_model(
            api_base_url=f'http://127.0.0.1:{port}/v1',
            model='gpt-4o-mini',
            timeout=2.0,
        )
        assert ok_404 is False
        assert '404' in msg_404 or 'fail' in msg_404.lower()
    finally:
        server.stop()
