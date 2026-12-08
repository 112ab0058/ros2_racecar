"""Unit tests for r550_vlm.languages and r550_vlm.preprocessing."""

import base64
import io
import pathlib

from PIL import Image as PilImage
import pytest
from sensor_msgs.msg import CompressedImage

from r550_vlm.languages import (
    build_system_prompt,
    DEFAULT_LANGUAGE,
    is_supported_language,
    SUPPORTED_LANGUAGES,
    validate_language,
)
from r550_vlm.preprocessing import preprocess_image


def _make_compressed_msg(
    width: int,
    height: int,
    *,
    fmt: str = 'JPEG',
    mode: str = 'RGB',
) -> CompressedImage:
    color = (20, 120, 220, 128) if mode == 'RGBA' else (20, 120, 220)
    img = PilImage.new(mode, (width, height), color=color)
    buf = io.BytesIO()
    img.save(buf, format=fmt)
    msg = CompressedImage()
    msg.format = fmt.lower()
    msg.data = buf.getvalue()
    return msg


def test_supported_languages_catalog_has_119_entries_and_valid_prompts() -> None:
    assert len(SUPPORTED_LANGUAGES) == 119
    assert DEFAULT_LANGUAGE == 'Chinese - Traditional Chinese'
    assert DEFAULT_LANGUAGE in SUPPORTED_LANGUAGES
    assert is_supported_language(DEFAULT_LANGUAGE)
    assert validate_language('Japanese') == 'Japanese'
    assert build_system_prompt(DEFAULT_LANGUAGE) == 'Always respond in Traditional Chinese.'
    assert build_system_prompt('English') == 'Always respond in English.'
    assert build_system_prompt('Arabic - Standard') == 'Always respond in Standard Arabic.'

    assert not is_supported_language('Klingon')
    with pytest.raises(ValueError):
        validate_language('Klingon')
    with pytest.raises(ValueError):
        build_system_prompt('')


def test_preprocess_downscales_only_when_exceeding_max_image_size() -> None:
    # Landscape 1280x720 -> 640x360
    landscape = _make_compressed_msg(1280, 720)
    res_land = preprocess_image(landscape, max_image_size=640, jpeg_quality=85)
    assert (res_land.width, res_land.height) == (640, 360)
    decoded = PilImage.open(io.BytesIO(res_land.jpeg_bytes))
    assert decoded.format == 'JPEG'
    assert decoded.size == (640, 360)

    # Data URL matches exact JPEG bytes
    assert res_land.data_url.startswith('data:image/jpeg;base64,')
    b64_payload = res_land.data_url.split(',', 1)[1]
    assert base64.b64decode(b64_payload) == res_land.jpeg_bytes

    # Portrait 900x1200 -> 480x640
    portrait = _make_compressed_msg(900, 1200)
    res_port = preprocess_image(portrait, max_image_size=640, jpeg_quality=85)
    assert (res_port.width, res_port.height) == (480, 640)


def test_preprocess_never_upscales_small_images_and_converts_rgba_png() -> None:
    small = _make_compressed_msg(320, 240, fmt='PNG', mode='RGBA')
    res_small = preprocess_image(small, max_image_size=640, jpeg_quality=85)
    assert (res_small.width, res_small.height) == (320, 240)
    decoded = PilImage.open(io.BytesIO(res_small.jpeg_bytes))
    assert decoded.format == 'JPEG'
    assert decoded.mode == 'RGB'
    assert decoded.size == (320, 240)


def test_preprocess_rejects_empty_or_corrupt_bytes() -> None:
    empty_msg = CompressedImage()
    empty_msg.format = 'jpeg'
    empty_msg.data = b''
    with pytest.raises(ValueError):
        preprocess_image(empty_msg)

    corrupt_msg = CompressedImage()
    corrupt_msg.format = 'jpeg'
    corrupt_msg.data = b'not-an-image'
    with pytest.raises(Exception):
        preprocess_image(corrupt_msg)


def test_no_cv_bridge_or_gradio_in_r550_vlm_package() -> None:
    pkg_dir = pathlib.Path(__file__).resolve().parent.parent / 'r550_vlm'
    for py_file in pkg_dir.rglob('*.py'):
        text = py_file.read_text(encoding='utf-8').lower()
        assert 'cv_bridge' not in text, f'Forbidden cv_bridge reference in {py_file}'
        assert 'gradio' not in text, f'Forbidden gradio reference in {py_file}'
