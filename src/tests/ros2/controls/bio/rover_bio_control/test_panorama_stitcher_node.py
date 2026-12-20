"""panorama_stitcher: StitchPanorama goal in, saved attempt folder and panorama out."""

from pathlib import Path

import cv2
import numpy as np
import pytest
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rover_bio_control.panorama.panorama_stitcher_node import PanoramaStitcherNode
from rover_bio_control.settings import PackageFiles
from rover_msgs.action import StitchPanorama
from rover_test_utils import Probe, wait_for
from sensor_msgs.msg import CompressedImage

pytestmark = pytest.mark.ros

ACTION = "biobox/stitch_panorama"


def build(folder):
    overrides = [Parameter("output_folder", value=str(folder))]
    return PanoramaStitcherNode(
        cli_args=PackageFiles().cli_args("panorama_stitcher"), parameter_overrides=overrides
    )


def textured_frames(count=6, frame_w=640, hfov_deg=60.0):
    """Overlapping JPEG cuts of a wide textured scene, and their pan angles in deg."""
    rng = np.random.default_rng(0)
    gradient = np.linspace(90, 160, 400, dtype=np.float32)[:, None, None]
    scene = np.repeat(np.repeat(gradient, 3000, axis=1), 3, axis=2)
    for _ in range(400):
        colour = tuple(int(v) for v in rng.integers(0, 255, 3))
        cx, cy = int(rng.integers(0, 3000)), int(rng.integers(0, 400))
        if rng.random() < 0.5:
            cv2.circle(scene, (cx, cy), int(rng.integers(5, 40)), colour, -1)
        else:
            corner = (cx + int(rng.integers(10, 60)), cy + int(rng.integers(10, 60)))
            cv2.rectangle(scene, (cx, cy), corner, colour, -1)
    scene = np.clip(scene, 0, 255).astype(np.uint8)
    step = (3000 - frame_w) // (count - 1)
    starts = [i * step for i in range(count)]
    frames = [jpeg(scene[:, x : x + frame_w]) for x in starts]
    return frames, [x * hfov_deg / frame_w for x in starts]


def jpeg(image):
    ok, buffer = cv2.imencode(".jpg", image)
    assert ok
    return CompressedImage(format="jpeg", data=buffer.tobytes())


def stitch(probe, frames, angles=()):
    client = ActionClient(probe, StitchPanorama, ACTION)
    wait_for(client.server_is_ready, 10, "the stitch server")
    goal = StitchPanorama.Goal(frames=frames, angles_deg=[float(a) for a in angles])
    sent = client.send_goal_async(goal)
    wait_for(sent.done, 10, "the goal answer")
    result = sent.result().get_result_async()
    wait_for(result.done, 60, "the stitch result")
    return result.result().result


def test_a_goal_is_stitched_saved_and_returned(ros, tmp_path):
    probe = Probe("stitch_caller")
    with ros.running(probe, build(tmp_path)):
        frames, angles = textured_frames()
        result = stitch(probe, frames, angles)
    assert result.success, result.message
    assert result.method == "features"
    assert Path(result.saved_path).exists()
    assert Path(result.saved_path).parent.parent == tmp_path
    assert result.panorama.format == "jpeg"
    image = cv2.imdecode(np.frombuffer(bytes(result.panorama.data), np.uint8), cv2.IMREAD_COLOR)
    assert image.shape[1] / image.shape[0] >= 3.0


def test_fewer_than_two_frames_fail(ros, tmp_path):
    probe = Probe("stitch_caller")
    with ros.running(probe, build(tmp_path)):
        frames, _ = textured_frames()
        result = stitch(probe, frames[:1])
    assert not result.success and result.method == "failed"
    assert result.message == "Need at least 2 overlapping frames"
    assert result.saved_path == ""


def test_a_bad_jpeg_fails_with_a_message(ros, tmp_path):
    probe = Probe("stitch_caller")
    with ros.running(probe, build(tmp_path)):
        frames, _ = textured_frames()
        frames[1] = CompressedImage(format="jpeg", data=b"not a jpeg")
        result = stitch(probe, frames)
    assert not result.success and result.method == "failed"
    assert result.message == "frame 1 is not a JPEG"
