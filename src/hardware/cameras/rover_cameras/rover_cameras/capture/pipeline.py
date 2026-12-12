"""The GStreamer pipeline of one LuckFox RTSP stream, and the OpenCV capture that runs it."""

from dataclasses import dataclass

import cv2

CODECS = ("h264", "h265")


@dataclass(frozen=True)
class Stream:
    """Where one camera streams from and how it is decoded."""

    address: str
    port: int
    path: str
    codec: str  # h264 or h265, as the board encodes
    hw_decode: bool  # True: the Jetson's nvv4l2decoder. False: software, any Linux machine
    latency_ms: int  # rtspsrc jitter buffer

    def __post_init__(self):
        if self.codec not in CODECS:
            raise ValueError(f"codec must be one of {', '.join(CODECS)}, got '{self.codec}'")
        if not self.address or any(c.isspace() or c == "!" for c in self.address + self.path):
            raise ValueError(
                f"camera address or path is not usable: '{self.address}' '{self.path}'"
            )

    @property
    def url(self):
        return f"rtsp://{self.address}:{self.port}/{self.path}"

    def pipeline(self):
        """The pipeline text. appsink holds one frame only, so a slow reader sees a fresh one."""
        if self.hw_decode:
            decode = "nvv4l2decoder ! nvvidconv ! video/x-raw,format=BGRx ! videoconvert"
        else:
            decode = f"avdec_{self.codec} ! videoconvert"
        return (
            f"rtspsrc location={self.url} latency={self.latency_ms} ! "
            f"rtp{self.codec}depay ! {self.codec}parse ! {decode} ! "
            "video/x-raw,format=BGR ! appsink max-buffers=1 drop=true sync=false"
        )


def open_pipeline(pipeline):
    """A running cv2 capture of `pipeline`; RuntimeError when it does not open."""
    capture = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
    if not capture.isOpened():
        capture.release()
        raise RuntimeError(f"could not open: {pipeline}")
    return capture
