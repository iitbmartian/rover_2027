"""Rate, timestamp, frame and exit rules of the system probes, on faked data."""

import pytest

pytest.importorskip("rclpy")
from rover_test_utils.system.expectations import FlowTopic  # noqa: E402
from rover_test_utils.system.flow_probe import Sample, flow_problems  # noqa: E402
from rover_test_utils.system.frame_probe import message_problems  # noqa: E402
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


def by_wheel(stamps):
    """Samples of a merged topic: (wheel, stamp) pairs, in arrival order, 0.01 s apart."""
    return [Sample(i * 0.01, s, 100.5, wheel) for i, (wheel, s) in enumerate(stamps)]


def test_two_sources_out_of_order_with_each_other_pass_with_per():
    spec = FlowTopic(name="/w", type="t", min_hz=5.0, max_hz=200.0, max_age=0.5, per="wheel")
    found = by_wheel([("fr", 100.02), ("fl", 100.01), ("fr", 100.04), ("fl", 100.03)])
    assert flow_problems(spec, found) == []
    # the same messages on a topic without per: the probe records no source, so all are compared
    merged = FlowTopic(name="/w", type="t", min_hz=5.0, max_hz=200.0, max_age=0.5)
    one_source = [Sample(s.arrived, s.stamp, s.now) for s in found]
    assert "backwards" in "\n".join(flow_problems(merged, one_source))


def test_one_source_going_back_is_named():
    spec = FlowTopic(name="/w", type="t", min_hz=5.0, max_hz=200.0, max_age=0.5, per="wheel")
    found = by_wheel([("fr", 100.02), ("fl", 100.01), ("fr", 100.01), ("fl", 100.03)])
    assert flow_problems(spec, found) == ["/w: stamps go backwards (wheel fr)"]


def test_a_message_with_other_frame_names_is_reported():
    entry = {"topic": "/odom", "frame": "odom", "child": "base"}
    assert message_problems([entry], {"/odom": ("odom", "base")}) == []
    assert "/odom" in message_problems([entry], {"/odom": ("map", "base")})[0]


def test_a_process_that_ended_is_found_in_the_launch_output():
    text = (
        "[INFO] [a-1]: process started with pid [3]\n"
        "[ERROR] [a-1]: process has died [pid 3, exit code 1, cmd 'x'].\n"
        "[INFO] [b-2]: process has finished cleanly [pid 4]\n"
    )
    assert exited_processes(text) == ["a-1", "b-2"]
