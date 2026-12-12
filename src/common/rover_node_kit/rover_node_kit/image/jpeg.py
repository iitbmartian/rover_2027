"""JPEG frames as sensor_msgs/CompressedImage carries them. Used by the cameras and the viewer."""

import cv2
import numpy as np


class JpegCodec:
    """Turns a BGR image into JPEG bytes and back.

    Example:
        data = JpegCodec.encode(frame, quality=60)
        frame = JpegCodec.decode(data)  # None when the bytes are not an image
    """

    @staticmethod
    def encode(frame, quality):
        """The JPEG bytes of `frame`, quality 1 to 100."""
        ok, encoded = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, int(quality)])
        if not ok:
            raise RuntimeError("JPEG encoding failed")
        return encoded.tobytes()

    @staticmethod
    def decode(data):
        """The BGR image of `data`, or None for empty or broken bytes."""
        buffer = np.frombuffer(bytes(data), dtype=np.uint8)
        if buffer.size == 0:
            return None
        return cv2.imdecode(buffer, cv2.IMREAD_COLOR)
