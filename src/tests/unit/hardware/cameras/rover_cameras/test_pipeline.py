"""The GStreamer pipeline text of a camera, and opening it."""

import dataclasses

import pytest
from rover_cameras.capture.pipeline import Stream, open_pipeline

pytestmark = pytest.mark.unit

STREAM = Stream("192.0.2.1", 554, "live/0", "h265", hw_decode=False, latency_ms=0)


def test_software_decode_of_h265():
    text = STREAM.pipeline()
    assert "location=rtsp://192.0.2.1:554/live/0 latency=0" in text
    assert "rtph265depay ! h265parse ! avdec_h265" in text


def test_appsink_keeps_one_frame_so_latency_cannot_grow():
    assert "appsink max-buffers=1 drop=true sync=false" in STREAM.pipeline()


def test_hardware_decode_uses_the_jetson_decoder():
    text = dataclasses.replace(STREAM, codec="h264", hw_decode=True).pipeline()
    assert "nvv4l2decoder" in text and "avdec" not in text and "rtph264depay" in text


@pytest.mark.parametrize(
    "change",
    [{"codec": "mjpeg"}, {"address": ""}, {"address": "a ! fakesink"}, {"path": "x ! y"}],
)
def test_a_wrong_stream_is_refused(change):
    with pytest.raises(ValueError):
        dataclasses.replace(STREAM, **change)


def test_a_pipeline_that_runs_gives_frames():
    capture = open_pipeline(
        "videotestsrc num-buffers=5 ! video/x-raw,width=64,height=48 ! videoconvert ! "
        "video/x-raw,format=BGR ! appsink"
    )
    ok, frame = capture.read()
    capture.release()
    assert ok and frame.shape == (48, 64, 3)


def test_a_pipeline_that_does_not_open_raises():
    with pytest.raises(RuntimeError, match="could not open"):
        open_pipeline("nosuchelement ! appsink")
