"""wheel_joints against fake board topics (hw/<w>/state, hw/<w>/health, hw/<w>/controls_command):
mobility/effort_cmd to the duties of motor1 (steering) and motor2 (drive), with the wheel chain
cases of support/board_cases/chains.yaml, and the counts of the boards to mobility/joint_states."""

import math
import struct
import time

import pytest
from board_case_book import case_file, frame_bytes
from rover_configs import ConfigFiles
from rover_joints.wheels.wheel_joints_node import WheelJointsNode
from rover_node_kit.values.wheels import WHEELS
from rover_test_utils import file_overrides, settle, wait_for
from std_msgs.msg import Bool
from wheel_joints_rig import JointsRig

pytestmark = pytest.mark.ros

CHAINS = case_file("chains")
COMMAND = CHAINS["wheel_command"]
JOINT_FILES = [
    ConfigFiles().path(name)
    for name in (
        "joints/mobility/wheels.yaml",
        "joints/mobility/calibration/sensors.yaml",
        "joints/mobility/calibration/filter.yaml",
    )
]


def duties(text):
    """(steer duty, drive duty) of a motors frame of the book: int16 x0.001, drive then steer."""
    drive, steer = struct.unpack("<hh", frame_bytes(text)[:4])
    return steer * 1e-3, drive * 1e-3


def same_duty(got, want):
    return got is not None and all(
        math.isclose(g, w, abs_tol=6e-4) for g, w in zip(got, want, strict=False)
    )


def node_with(**values):
    return WheelJointsNode(
        parameter_overrides=file_overrides("wheel_joints", *JOINT_FILES, **values)
    )


def on_the_bus(rig, expect, timeout=8.0):
    """Wait until every wheel of `expect` is sent that duty, then see that it stays."""
    wanted = {w: duties(d) for w, d in expect.items()}
    wait_for(
        lambda: all(same_duty(rig.last_duty(w), d) for w, d in wanted.items()),
        timeout,
        f"the duties {expect}",
    )
    settle(0.3)
    assert all(same_duty(rig.last_duty(w), d) for w, d in wanted.items()), {
        w: rig.last_duty(w) for w in wanted
    }


@pytest.fixture
def commanded(ros):
    rig = JointsRig()
    node = node_with()
    try:
        with ros.running(rig.probe, node):
            rig.report()
            yield rig
    finally:
        node.destroy_node()


@pytest.mark.parametrize("case", COMMAND["steady"], ids=lambda c: c["id"])
@pytest.mark.limit(90)
def test_an_effort_gives_the_duties_of_the_book(commanded, case):
    commanded.efforts = case["efforts"]
    on_the_bus(commanded, case["expect"])


@pytest.mark.limit(90)
def test_the_hysteresis_holds_the_duty_between_stop_and_start(commanded):
    case = COMMAND["hysteresis"][0]
    for step in case["steps"]:
        commanded.efforts = {case["joint"]: step["effort"]}
        on_the_bus(commanded, {case["wheel"]: step["expect"]})


@pytest.mark.limit(60)
def test_zero_duty_goes_out_from_the_start_with_no_effort(commanded):
    case = COMMAND["zeros_from_the_start"]
    wait_for(
        lambda: all(len(commanded.commands(w)) >= case["frames_at_least"] for w in WHEELS),
        case["within"] + 4.0,
        f"{case['frames_at_least']} zero commands of each wheel",
    )
    zero = duties(case["expect"])
    assert all(same_duty(c[1:], zero) for w in WHEELS for c in commanded.commands(w))


@pytest.mark.limit(60)
def test_one_effort_repeats_and_falls_to_zero_after_the_timeout(commanded):
    case = COMMAND["silence"]
    commanded.effort.publish(commanded.effort_message(case["efforts"]))
    wheel = case["wheel"]
    moving, zero = duties(case["expect_while"]), duties(case["expect_after"])
    wait_for(lambda: same_duty(commanded.last_duty(wheel), moving), 5.0, "the effort")
    wait_for(lambda: same_duty(commanded.last_duty(wheel), zero), 5.0, "the zero")
    frames = [c[1:] for c in commanded.commands(wheel)]
    assert sum(same_duty(f, moving) for f in frames) >= case["repeats_at_least"]


@pytest.mark.limit(60)
def test_a_brake_sends_zero_at_once_and_the_effort_returns_after_it(commanded):
    case = COMMAND["brake"]
    commanded.efforts = case["efforts"]
    wheel = case["wheel"]
    moving, braked = duties(case["moving"]), duties(case["braked"])
    wait_for(lambda: same_duty(commanded.last_duty(wheel), moving), 8.0, "the effort")
    start = time.monotonic()
    commanded.brake.publish(Bool(data=True))
    wait_for(lambda: same_duty(commanded.last_duty(wheel), braked), 5.0, "the brake")
    assert time.monotonic() - start < case["within"] + 0.2
    settle(0.3)
    assert same_duty(commanded.last_duty(wheel), braked)  # the effort is still published
    commanded.brake.publish(Bool(data=False))
    wait_for(lambda: same_duty(commanded.last_duty(wheel), moving), 5.0, "the release")


@pytest.mark.limit(60)
def test_a_board_that_is_not_ready_is_sent_nothing_and_the_others_still_are(commanded):
    case = COMMAND["board_not_ready"]
    commanded.efforts = case["efforts"]
    on_the_bus(commanded, case["expect"])
    silent, others = case["silent"], case["others"]
    commanded.report(healthy=others, unready=[silent])
    settle(0.7)  # ready_grace is 0.4 s
    counts = {w: len(commanded.commands(w)) for w in WHEELS}
    settle(case["quiet_for"])
    assert len(commanded.commands(silent)) == counts[silent]
    assert all(len(commanded.commands(w)) > counts[w] for w in others)
    commanded.report()
    wait_for(lambda: len(commanded.commands(silent)) > counts[silent], 5.0, "the board back")


@pytest.mark.limit(60)
def test_a_board_whose_report_is_older_than_health_timeout_is_sent_nothing(ros):
    rig = JointsRig()
    node = node_with(health_timeout=0.3)
    try:
        with ros.running(rig.probe, node):
            rig.report()
            wait_for(lambda: rig.commands("fr"), 8.0, "the first command")
            settle(0.6)
            count = len(rig.commands("fr"))
            settle(0.3)
            assert len(rig.commands("fr")) == count
    finally:
        node.destroy_node()


@pytest.mark.limit(60)
def test_no_board_is_commanded_before_its_first_report(ros):
    rig = JointsRig()
    node = node_with()
    try:
        with ros.running(rig.probe, node):
            settle(0.5)
            assert all(not rig.commands(w) for w in WHEELS)
    finally:
        node.destroy_node()


@pytest.mark.limit(60)
def test_a_new_effort_goes_out_at_once_and_two_are_spaced(commanded):
    case = COMMAND["pacing"]
    wheel, first, second = case["wheel"], case["first"], case["second"]
    settle(0.5)
    sent = commanded.probe.get_clock().now().nanoseconds * 1e-9
    commanded.effort.publish(commanded.effort_message({"fr_drive": first["effort"]}))
    one, two = duties(first["expect"]), duties(second["expect"])
    # The zero repeats go out every 10 ms, and an effort that comes less than min_send_interval
    # after one waits for the spacing. Two efforts published together would then give only the
    # newer one, so the second follows once the first is on the bus.
    wait_for(
        lambda: any(t >= sent and same_duty(c, one) for t, *c in commanded.commands(wheel)),
        5.0,
        "the first effort",
    )
    commanded.effort.publish(commanded.effort_message({"fr_drive": second["effort"]}))
    wait_for(lambda: same_duty(commanded.last_duty(wheel), two), 5.0, "the second one")
    frames = [(t, tuple(c)) for t, *c in commanded.commands(wheel) if t >= sent]
    first_at = next(t for t, c in frames if same_duty(c, one))
    second_at = next(t for t, c in frames if same_duty(c, two))
    assert first_at - sent < case["at_once_within"]
    assert second_at - first_at >= case["spacing_at_least"]


@pytest.mark.limit(60)
def test_no_joint_states_come_without_board_states_and_health_says_why(commanded):
    settle(1.0)
    assert not commanded.joint_states()
    wait_for(lambda: commanded.health().get("joint_states"), 10.0, "the health report")
    top = commanded.health()["joint_states"]
    assert top.message.startswith("not published: fl_steer")
    assert commanded.health()["fl_steer"].message == "no_state"


@pytest.mark.limit(60)
def test_a_board_that_is_not_ready_is_named_by_the_health(ros):
    rig = JointsRig()
    node = node_with()
    try:
        with ros.running(rig.probe, node):
            rig.efforts = {"fr_drive": 0.5}  # with no effort the row says no_effort first
            rig.report(healthy=["fr", "fl", "br"], unready=["bl"])
            wait_for(lambda: rig.health().get("bl_steer"), 10.0, "the health report")
            settle(0.5)
            assert rig.health()["bl_steer"].message in ("board_not_ready", "no_state")
            assert rig.health()["commands"].message == "board_not_ready"
    finally:
        node.destroy_node()


def now(rig):
    return rig.probe.get_clock().now().nanoseconds * 1e-9


def steer_duties(rig, wheel, since):
    """The steering duties sent to a wheel from the time `since` on."""
    return [duty for t, duty, _ in rig.commands(wheel) if t >= since]


@pytest.mark.parametrize("pressed, blocked", [((1, 0), -1.0), ((0, 1), 1.0)])
@pytest.mark.parametrize("effort", [0.5, -0.5])
@pytest.mark.limit(60)
def test_no_steering_duty_goes_into_a_pressed_end_stop_and_the_row_says_so(
    commanded, pressed, blocked, effort
):
    """limit1 blocks a negative duty and limit2 a positive one, as sent to the board: one of the
    two efforts is cut whatever cmd_sign is, and the other goes through."""
    commanded.keep_ready = True
    commanded.limits = {"fl": pressed}
    commanded.efforts = {"fl_steer": effort}
    wait_for(lambda: commanded.health().get("fl_steer"), 10.0, "the health report")
    settle(1.0)
    since = now(commanded)
    settle(1.0)
    sent = steer_duties(commanded, "fl", since)
    assert sent and all(duty * blocked <= 0.0 for duty in sent)
    row = commanded.health()["fl_steer"]
    values = {kv.key: kv.value for kv in row.values}
    assert values["limit1" if pressed[0] else "limit2"] == "pressed"
    assert values["limit2" if pressed[0] else "limit1"] == "released"
    assert row.message.startswith("limit_pressed")
    was_cut = all(duty == 0.0 for duty in sent)
    assert was_cut == ("cut" in row.message)
    commanded.limits = {"fl": (0, 0)}  # released: the duty goes through at once
    released = now(commanded)
    wait_for(
        lambda: any(d != 0.0 for d in steer_duties(commanded, "fl", released)), 5.0, "the release"
    )


@pytest.mark.limit(60)
def test_a_wheel_with_no_switches_reported_is_not_held_back(commanded):
    commanded.keep_ready = True
    commanded.limits = {"fl": (-1, -1)}
    commanded.efforts = {"fl_steer": 0.5}
    wait_for(lambda: commanded.last_duty("fl") not in (None, (0.0, 0.0)), 8.0, "a duty")
    wait_for(lambda: commanded.health().get("fl_steer"), 10.0, "the health report")
    values = {kv.key: kv.value for kv in commanded.health()["fl_steer"].values}
    assert values["limit1"] == values["limit2"] == "not_reported"


def newest(rig):
    """{joint: (position, velocity)} of the newest mobility/joint_states, empty before any."""
    found = rig.joint_states()
    if not found:
        return {}
    last = found[-1]
    return dict(zip(last.name, zip(last.position, last.velocity, strict=True), strict=True))


@pytest.mark.limit(60)
def test_the_counts_of_the_boards_become_the_angles_of_the_joints(commanded):
    """fl of the config files: its magnet zero, drive 28 x 377.22 counts per turn and read_sign -1.
    410 counts below the zero is -0.629 rad, give or take the magnet correction, and 500 drive
    counts are -0.297 rad."""
    zero = file_overrides("wheel_joints", *JOINT_FILES)
    zero = next(p.value for p in zero if p.name == "sensors.fl.steer.magnet_zero")
    commanded.keep_ready = True
    commanded.magnets = {"fl": (zero - 410) % 4096}
    commanded.limits = {}
    wait_for(lambda: len(newest(commanded)) == 2 * len(WHEELS), 10.0, "all eight joints")
    assert newest(commanded)["fl_steer"][0] == pytest.approx(-410 / 4096 * math.tau, abs=0.03)
    assert newest(commanded)["fl_drive"] == pytest.approx((0.0, 0.0), abs=1e-6)
    for count in range(50, 501, 50):
        commanded.drive_counts = {"fl": count}
        settle(0.1)
    turned = -500 / (28.0 * 377.22) * math.tau
    wait_for(
        lambda: math.isclose(newest(commanded)["fl_drive"][0], turned, abs_tol=1e-3),
        5.0,
        "the turn of the wheel",
    )
    assert newest(commanded)["fl_drive"][1] < 0.0


@pytest.mark.limit(60)
def test_joint_states_stop_when_one_board_is_no_longer_ready(commanded):
    """One missing steering angle stops every joint state, so the controller stops the rover."""
    commanded.keep_ready = True
    commanded.limits = {}
    wait_for(lambda: newest(commanded), 10.0, "the joint states")
    commanded.keep_ready = False
    commanded.report(healthy=["fr", "fl", "br"], unready=["bl"])
    settle(0.5)
    count = len(commanded.joint_states())
    settle(0.5)
    assert len(commanded.joint_states()) == count
    commanded.report()
    wait_for(lambda: len(commanded.joint_states()) > count, 5.0, "the joint states again")
