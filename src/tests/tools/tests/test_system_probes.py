"""Rate, timestamp, frame and exit rules of the system probes, on faked data."""

import pytest

pytest.importorskip("rclpy")
from rover_test_utils.system.expectations import FlowTopic, Frames  # noqa: E402
from rover_test_utils.system.flow_probe import Sample, flow_problems  # noqa: E402
from rover_test_utils.system.frame_probe import frame_problems  # noqa: E402
from rover_test_utils.system.stack import exited_processes  # noqa: E402

pytestmark = pytest.mark.unit

SPEC = FlowTopic(name="/a", type="t", min_hz=5.0, max_hz=20.0, max_age=0.5)


def samples(count=11, step=0.1, age=0.0, backwards=False):
    stamps = [100.0 + i * step - age for i in range(count)]
    if backwards:
        stamps.reverse()
    return [Sample(i * step, stamp, 100.0 + i * step) for i, stamp in enumerate(stamps)]


def test_a_steady_topic_passes():
    assert flow_problems(SPEC, samples()) == []


@pytest.mark.parametrize(
    "found,word",
    [
        ([], "no data"),
        (samples(step=0.5), "Hz"),
        (samples(step=0.01), "Hz"),
        (samples(age=2.0), "old"),
        (samples(age=-2.0), "future"),
        (samples(backwards=True), "backwards"),
    ],
)
def test_bad_data_is_reported(found, word):
    assert word in "\n".join(flow_problems(SPEC, found))


FRAMES = Frames(
    broadcasters=["state"],
    edges=[{"parent": "odom", "child": "base"}],
    messages=[{"topic": "/odom", "frame": "odom", "child": "base"}],
)


def frames(broadcasters=("state",), edges=(("odom", "base"),), messages=None):
    messages = {"/odom": ("odom", "base")} if messages is None else messages
    return "\n".join(frame_problems(FRAMES, broadcasters, edges, messages))


def test_the_expected_frames_pass():
    assert frames() == ""


def test_frame_faults_are_reported():
    assert "missing" in frames(edges=())
    assert "two parents" in frames(edges=(("odom", "base"), ("map", "base")))
    assert "second broadcaster" not in frames()
    assert "other" in frames(broadcasters=("state", "other"))
    assert "/odom" in frames(messages={"/odom": ("map", "base")})


def test_a_process_that_ended_is_found_in_the_launch_output():
    text = (
        "[INFO] [a-1]: process started with pid [3]\n"
        "[ERROR] [a-1]: process has died [pid 3, exit code 1, cmd 'x'].\n"
        "[INFO] [b-2]: process has finished cleanly [pid 4]\n"
    )
    assert exited_processes(text) == ["a-1", "b-2"]
