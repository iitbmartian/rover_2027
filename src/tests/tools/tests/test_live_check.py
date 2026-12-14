"""Judging rules of the live stack check, on made up graph, rate and TF data."""

import sys
from dataclasses import replace
from pathlib import Path

import pytest

TOOLS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS / "live"))
from expected_stack import ExpectedStack  # noqa: E402
from graph.stack_judge import Endpoint, StackJudge  # noqa: E402

pytestmark = pytest.mark.unit

FILE = TOOLS / "live" / "live_stack.yaml"


def stack(target="mock"):
    return ExpectedStack.load(FILE, target)


def healthy(expected):
    """Endpoints that satisfy every topic of the expectations."""
    found = []
    for topic in expected.topics:
        for side, nodes in (("pub", topic.publishers), ("sub", topic.subscribers)):
            for node in nodes or ["someone"]:
                qos = topic.qos or "reliable, volatile"
                found.append(Endpoint(topic.name, node, side, topic.type, qos))
    return found


def judge(target="mock"):
    return StackJudge(stack(target))


def test_a_healthy_graph_has_no_problems():
    expected = stack()
    assert StackJudge(expected).wiring(healthy(expected)) == []


def test_the_adapter_of_a_target_fills_the_placeholders():
    topics = {t.key: t for t in stack("real").topics}
    assert topics["effort"].subscribers == ("drive_actuator",)
    assert topics["feedback"].publishers == ("drive_sensor",)


def test_an_unknown_target_is_refused():
    with pytest.raises(ValueError, match="moon"):
        stack("moon")


def test_a_missing_node_is_named_and_an_extra_one_passes():
    names = [*stack().nodes, "extra"]
    names.remove("estop")
    assert judge().nodes(names) == ["node estop: not in the graph"]


def test_a_node_name_used_twice_is_reported():
    assert judge().nodes([*stack().nodes, "estop"]) == ["node estop: 2 nodes with this name"]


@pytest.mark.parametrize("side, word", [("pub", "publisher"), ("sub", "subscriber")])
def test_a_topic_without_one_side_is_reported(side, word):
    expected = stack()
    ends = [e for e in healthy(expected) if not (e.topic == "/cmd_vel" and e.side == side)]
    assert any(f"/cmd_vel: no {word}" in p for p in StackJudge(expected).wiring(ends))


def test_a_wrong_type_is_reported():
    expected = stack()
    ends = [*healthy(expected), Endpoint("/cmd_vel", "x", "pub", "std_msgs/msg/Bool", "reliable")]
    assert any("/cmd_vel: types" in p for p in StackJudge(expected).wiring(ends))


@pytest.mark.parametrize(
    "published, heard, connects",
    [
        ("reliable, volatile", "best effort, volatile", True),
        ("best effort, volatile", "reliable, volatile", False),
        ("reliable, transient local", "reliable, volatile", True),
        ("reliable, volatile", "reliable, transient local", False),
    ],
)
def test_qos_compatibility(published, heard, connects):
    assert StackJudge.connects(published, heard) is connects


def test_a_latched_topic_published_volatile_is_reported():
    expected = stack()
    ends = [
        Endpoint(e.topic, e.node, e.side, e.type, "reliable, volatile") for e in healthy(expected)
    ]
    assert any("transient local" in p for p in StackJudge(expected).wiring(ends))


def test_rates_inside_slower_and_silent():
    name = "/mobility/wheel_feedback"
    good = {t.name: [i / 150.0 for i in range(300)] for t in stack().rated}
    good["/mobility/state"] = [i / 10.0 for i in range(40)]
    good["/mobility/wheel_setpoints"] = [i / 100.0 for i in range(200)]
    good["/mobility/effort_cmd"] = [i / 100.0 for i in range(200)]
    good["/safety/estop"] = [i / 2.0 for i in range(8)]
    assert judge().rates(good) == []
    slow = {**good, name: [i / 20.0 for i in range(40)]}
    assert judge().rates(slow) == [f"{name}: 20.0 Hz, expected 100.0 to 240.0"]
    silent = {**good, name: []}
    assert judge().rates(silent) == [f"{name}: no data"]


def test_an_open_rate_only_needs_data():
    topics = {t.key: t for t in stack("real").rated}
    assert topics["feedback"].hz is None
    arrived = {t.name: [0.0, 1.0] for t in stack("real").rated}
    assert not any("wheel_feedback" in p for p in judge("real").rates(arrived))


def test_one_tree_under_the_root_passes():
    assert judge().frames([("odom", "base_link")]) == []


@pytest.mark.parametrize(
    "edges",
    [
        [],
        [("odom", "base_link"), ("map", "camera")],
        [("odom", "base_link"), ("base_footprint", "base_link")],
    ],
)
def test_a_missing_split_or_doubled_tree_fails(edges):
    assert judge().frames(edges)


def test_a_target_without_a_root_judges_no_frames():
    assert StackJudge(replace(stack("real"), tf_root=None)).frames([]) == []


def test_every_word_of_a_kill_command_is_text():
    # an unquoted -9 is read as a number, which subprocess refuses
    for command in stack().drive["kill"].values():
        assert all(isinstance(word, str) for word in command), command


def test_real_wheels_are_driven_only_with_the_wheels_off_the_ground(capsys):
    import live_check

    with pytest.raises(SystemExit):
        live_check.main(["real", "--drive"])
    assert "--wheels-off-ground" in capsys.readouterr().err
