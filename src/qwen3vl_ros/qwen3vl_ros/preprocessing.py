"""CompressedImage decoding, proportional downscaling, and JPEG encoding."""

from dataclasses import dataclass
import io

from PIL import Image as PilImage
from sensor_msgs.msg import CompressedImage


@dataclass(frozen=True)
class PreprocessedFrame:
    """Result of preprocessing a ROS CompressedImage message into JPEG bytes."""

    jpeg_bytes: bytes
    width: int
    height: int


def preprocess_image(
    msg: CompressedImage,
    max_image_size: int = 640,
    jpeg_quality: int = 85,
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
    return PreprocessedFrame(
        jpeg_bytes=buf.getvalue(),
        width=width,
        height=height,
    )
