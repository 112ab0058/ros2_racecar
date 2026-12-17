"""CompressedImage decoding, proportional downscaling, JPEG encoding, and Base64 data URL."""

import base64
from dataclasses import dataclass
import io

from PIL import Image as PilImage
from sensor_msgs.msg import CompressedImage

# Ref: docs/REFERENCE.md#ENV-CONFIG (640 px longest side fits 2048 VLM context budget)
DEFAULT_MAX_IMAGE_SIZE_PX = 640
DEFAULT_JPEG_QUALITY = 85


@dataclass(frozen=True)
class PreprocessedFrame:
    """Result of preprocessing a ROS CompressedImage message into JPEG bytes and data URL."""

    jpeg_bytes: bytes
    width: int
    height: int
    data_url: str


def encode_jpeg_data_url(jpeg_bytes: bytes) -> str:
    """Encode raw JPEG bytes into a Base64 data URL."""
    encoded = base64.b64encode(jpeg_bytes).decode('ascii')
    return f'data:image/jpeg;base64,{encoded}'


def preprocess_image(
    msg: CompressedImage,
    max_image_size: int = DEFAULT_MAX_IMAGE_SIZE_PX,
    jpeg_quality: int = DEFAULT_JPEG_QUALITY,
) -> PreprocessedFrame:
    """Decode CompressedImage to RGB, downscale only if longest > max_image_size, encode JPEG."""
    raw_bytes = bytes(msg.data)
    if not raw_bytes:
        raise ValueError('CompressedImage data is empty')

    with PilImage.open(io.BytesIO(raw_bytes)) as opened:
        opened.load()
        pil_image = opened.convert('RGB')

    width, height = pil_image.size
    longest = max(width, height)
    if max_image_size > 0 and longest > max_image_size:
        scale = max_image_size / float(longest)
        new_width = max(int(round(width * scale)), 1)
        new_height = max(int(round(height * scale)), 1)
        pil_image = pil_image.resize((new_width, new_height), PilImage.Resampling.LANCZOS)
        width, height = pil_image.size

    buf = io.BytesIO()
    pil_image.save(buf, format='JPEG', quality=jpeg_quality)
    jpeg_bytes = buf.getvalue()
    return PreprocessedFrame(
        jpeg_bytes=jpeg_bytes,
        width=width,
        height=height,
        data_url=encode_jpeg_data_url(jpeg_bytes),
    )
