"""The live frame rules on faked transforms."""

import pytest

pytest.importorskip("rclpy")
from rover_test_utils.frames import Frame  # noqa: E402
from rover_test_utils.system.frame_probe import Seen, TransformRules  # noqa: E402

pytestmark = pytest.mark.unit

EXPECTED = {
    "base": Frame("base", "odom", ("ekf",), "moving", 0.5),
    "lidar": Frame("lidar", "base", ("rsp",), "static", None),
}
NOW = 100.0
POSE = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)


def base(**changes):
    values = dict(child="base", parent="odom", node="ekf", static=False, stamp=99.9)
    return Seen(**{**values, "received": 99.9, "pose": POSE, **changes})


def lidar(**changes):
    return base(**{"child": "lidar", "parent": "base", "node": "rsp", "static": True, **changes})


def problems(*seen, publishers=("ekf", "rsp")):
    return "\n".join(TransformRules(EXPECTED, 0.1).problems(list(seen), set(publishers), NOW))


def test_the_expected_transforms_pass():
    assert problems(base(), lidar(stamp=1.0)) == ""


@pytest.mark.parametrize(
    "seen,words",
    [
        ([lidar()], ["base", "missing", "odom", "ekf"]),
        ([base(), lidar(parent="mast")], ["lidar", "parent mast", "rsp", "disconnected"]),
        ([base(), lidar(), base(node="other")], ["base", "two nodes", "ekf", "other", "odom"]),
        ([base(node="rsp"), lidar()], ["base", "published by rsp", "ekf"]),
        ([base(), base(parent="map"), lidar()], ["base", "parent changes", "map", "odom", "ekf"]),
        ([base(stamp=90.0, received=90.0), lidar()], ["base", "stale", "odom", "ekf"]),
        ([base(stamp=99.0, received=99.2), lidar()], ["base", "stale", "up to 1.00 s old"]),
        ([base(stamp=101.0), lidar()], ["base", "future", "ekf"]),
        ([base(), lidar(), lidar(pose=(1.0, *POSE[1:]))], ["lidar", "moves", "base", "rsp"]),
        ([base(), lidar(static=False)], ["lidar", "on /tf,", "static"]),
        ([base(static=True), lidar()], ["base", "/tf_static", "moving"]),
        ([base(), lidar(), base(child="x", node="rsp")], ["x", "not expected", "rsp"]),
    ],
)
def test_a_fault_is_named_with_frame_parent_and_nodes(seen, words):
    found = problems(*seen)
    assert [word for word in words if word not in found] == [], found


def stream(begin, end, period, lag=0.0):
    """Transforms of base that arrive every period, each lag older than its arrival."""
    count = round((end - begin) / period)
    times = [begin + i * period for i in range(count)]
    return [base(stamp=t - lag, received=t) for t in times]


def judged(seen, since=98.0):
    rules = TransformRules(EXPECTED, 0.1)
    return "\n".join(rules.problems([*seen, lidar()], {"ekf", "rsp"}, NOW, since))


def test_one_pause_of_a_busy_machine_passes():
    assert judged(stream(98.0, 98.6, 0.05) + stream(99.3, 100.0, 0.05)) == ""


def test_a_pause_at_the_very_end_passes():
    assert judged(stream(98.0, 99.3, 0.05)) == ""


def test_old_stamps_from_the_start_up_do_not_count():
    late = [base(stamp=90.0, received=91.0)]
    assert judged([*late, *stream(91.0, 100.0, 0.05)]) == ""


@pytest.mark.parametrize(
    "seen",
    [
        stream(98.0, 100.0, 0.05, lag=0.7),  # every one comes late
        stream(90.0, 98.1, 0.05),  # it stopped
        stream(92.0, 100.0, 2.0),  # it comes too rarely
    ],
)
def test_a_frame_that_is_old_most_of_the_time_is_stale(seen):
    assert "frame base: stale for" in judged(seen)


def test_a_tf_publisher_that_owns_nothing_is_reported():
    assert "stray" in problems(base(), lidar(), publishers=("ekf", "rsp", "stray"))


def test_an_owner_with_no_publisher_is_reported():
    assert "rsp does not publish" in problems(base(), lidar(), publishers=("ekf",))


def test_a_target_without_transforms_accepts_silence_only():
    rules = TransformRules({}, 0.1)
    assert rules.problems([], set(), NOW) == []
    assert rules.problems([base()], {"ekf"}, NOW) != []
