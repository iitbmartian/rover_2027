"""wheel_boards against fake board topics (hw/<w>/state, hw/<w>/health, hw/<w>/command), checked
with the wheel chain cases of support/board_cases/chains.yaml through the views of the wheel book:
mobility/effort_cmd to the duties of motor1 (steering) and motor2 (drive), and board states to
mobility/wheel_feedback and mobility/joint_states."""

import math
import struct
import time

import pytest
from board_case_book import case_file, frame_bytes
from rover_configs import ConfigFiles
from rover_drive_control.boards.wheel_boards_node import WheelBoardsNode
from rover_msgs.msg import WheelModuleState
from rover_node_kit.values.wheels import WHEELS
from rover_test_utils import file_overrides, settle, wait_for
from std_msgs.msg import Bool
from wheel_boards_rig import BoardsRig

pytestmark = pytest.mark.ros

CHAINS = case_file("chains")
COMMAND, FEEDBACK = CHAINS["wheel_command"], CHAINS["wheel_feedback"]
REAL_DRIVE = ConfigFiles().path("mobility/targets/real_drive.yaml")


def duties(text):
    """(steer duty, drive duty) of a motors frame of the book: int16 x0.001, drive then steer."""
    drive, steer = struct.unpack("<hh", frame_bytes(text)[:4])
    return steer * 1e-3, drive * 1e-3


def same_duty(got, want):
    return got is not None and all(
        math.isclose(g, w, abs_tol=6e-4) for g, w in zip(got, want, strict=False)
    )


def node_with(**values):
    return WheelBoardsNode(parameter_overrides=file_overrides("wheel_boards", REAL_DRIVE, **values))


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
    rig = BoardsRig()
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
    on_the_bus(commanded, dict.fromkeys(WHEELS, case["expect"]))
    silent, others = case["silent"], case["others"]
    commanded.report(healthy=others, unready=[silent])
    settle(0.2)
    counts = {w: len(commanded.commands(w)) for w in WHEELS}
    settle(case["quiet_for"])
    assert len(commanded.commands(silent)) == counts[silent]
    assert all(len(commanded.commands(w)) > counts[w] for w in others)
    commanded.report()
    wait_for(lambda: len(commanded.commands(silent)) > counts[silent], 5.0, "the board back")


@pytest.mark.limit(60)
def test_a_board_whose_report_is_older_than_health_timeout_is_sent_nothing(ros):
    rig = BoardsRig()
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
    rig = BoardsRig()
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


@pytest.fixture
def sensed(ros):
    rig = BoardsRig()
    node = node_with()
    try:
        with ros.running(rig.probe, node):
            yield rig
    finally:
        node.destroy_node()


def modules(rig):
    return rig.modules()


def send(rig, wheel, frame, now=None, age=0.0, steer_flags=0):
    """One frame of the book: the two motor sensor frames of a board, `age` s more before now."""
    steer = bytearray(frame_bytes(frame["steer"]))
    steer[0] |= steer_flags
    rig.motor_frames(wheel, bytes(steer), frame_bytes(frame["drive"]), frame["age"] + age, now)


def feed_all(rig, wheels, age=None):
    """The frames of every wheel in time order, so each set of them completes together."""
    now = rig.probe.get_clock().now()
    for index in range(max(len(spec["frames"]) for spec in wheels.values())):
        for wheel, spec in wheels.items():
            send(rig, wheel, spec["frames"][index], now, (age or {}).get(wheel, 0.0))
        settle(0.01)


def same(got, want):
    return math.isclose(got, want, rel_tol=1e-3, abs_tol=1e-4)


@pytest.mark.limit(60)
def test_four_ready_wheels_become_one_feedback(sensed):
    wheels = FEEDBACK["complete_set"]["wheels"]
    sensed.report()
    settle(0.2)
    feed_all(sensed, wheels)

    def complete():
        found = modules(sensed)
        return set(found) == set(WHEELS) and all(
            same(found[w].steer_position, s["steer"]) for w, s in wheels.items()
        )

    wait_for(complete, 10.0, "a feedback with the four wheels")
    for wheel, spec in wheels.items():
        got = modules(sensed)[wheel]
        assert same(got.drive_velocity, spec["speed"]), wheel
        assert same(got.drive_current, spec["drive_current"]), wheel
        assert same(got.steer_current, spec["steer_current"]), wheel
        assert got.flags & (WheelModuleState.STEER_VALID | WheelModuleState.DRIVE_VALID) == 3
    joints = sensed.probe.messages("mobility/joint_states", last=1)[0]
    velocity = dict(zip(joints.name, joints.velocity, strict=True))
    assert same(velocity["fl_drive"], wheels["fl"]["speed"])


def stream(rig, case):
    now = rig.probe.get_clock().now()
    for frame in case["frames"]:
        send(rig, case["wheel"], frame, now)


def within(found, expect):
    return all(
        math.isclose(getattr(found, name), want["value"], abs_tol=want["abs"])
        for name, want in expect.items()
    )


@pytest.mark.limit(60)
def test_the_counts_and_the_stamps_give_the_rates_and_the_wheel_angle(sensed):
    case = FEEDBACK["rates"]
    sensed.report()
    settle(0.2)
    stream(sensed, case)

    def values():
        found = modules(sensed).get(case["wheel"])
        return found and within(found, case["expect"])

    wait_for(values, 10.0, f"the values {case['expect']}")


@pytest.mark.limit(60)
def test_the_motion_of_a_pause_is_in_the_wheel_angle(sensed):
    case = FEEDBACK["gap"]
    sensed.report()
    settle(0.2)
    stream(sensed, case)
    wait_for(
        lambda: (
            case["wheel"] in modules(sensed)
            and within(modules(sensed)[case["wheel"]], case["expect"])
        ),
        10.0,
        f"the values {case['expect']}",
    )


def absent(rig, wheel, others):
    """Wait for a feedback of the other wheels, and see that `wheel` was in none of them."""
    wait_for(lambda: set(others) <= set(modules(rig)), 10.0, f"a feedback of {others}")
    for message in rig.probe.messages("mobility/wheel_feedback"):
        assert wheel not in {m.wheel for m in message.modules}


@pytest.mark.limit(60)
@pytest.mark.parametrize("name", ["not_ready", "unhealthy", "stale_stamp"])
def test_a_wheel_that_cannot_be_used_is_not_in_the_feedback(sensed, name):
    case = FEEDBACK[name]
    wheel = case["wheel"]
    wheels = FEEDBACK["complete_set"]["wheels"]
    if name == "not_ready":
        sensed.report(healthy=[w for w in WHEELS if w != wheel], unready=[wheel])
    elif name == "unhealthy":
        sensed.report(healthy=[w for w in WHEELS if w != wheel])  # no report of that board
    else:
        sensed.report()
    settle(0.2)
    feed_all(sensed, wheels, age={wheel: case.get("age", 0.0)})
    absent(sensed, wheel, [w for w in WHEELS if w != wheel])


@pytest.mark.limit(60)
def test_a_pressed_switch_in_the_next_frame_shows_in_the_flags(sensed):
    case = FEEDBACK["limit_in_the_next_frame"]
    wheel, mask = case["wheel"], WheelModuleState.LIMIT_SWITCH | WheelModuleState.LIMIT_LEFT
    sensed.report()
    settle(0.2)
    frame = FEEDBACK["complete_set"]["wheels"][wheel]["frames"][-1]
    send(sensed, wheel, frame)
    wait_for(lambda: wheel in modules(sensed), 10.0, "the wheel in the feedback")
    assert modules(sensed)[wheel].flags & mask == case["flags_before"]
    settle(0.02)
    send(sensed, wheel, frame, steer_flags=case["steer_flags"])
    wait_for(
        lambda: (
            wheel in modules(sensed) and modules(sensed)[wheel].flags & mask == case["flags_after"]
        ),
        10.0,
        "the limit flags",
    )


@pytest.mark.limit(60)
def test_a_switch_on_a_repeated_sample_adds_nothing_to_the_wheel_angle(sensed):
    case = FEEDBACK["limit_without_a_new_sample"]
    wheel = case["wheel"]
    sensed.report()
    settle(0.2)
    for frame in FEEDBACK["complete_set"]["wheels"][wheel]["frames"]:
        send(sensed, wheel, frame)
        settle(0.02)
    wait_for(lambda: wheel in modules(sensed), 10.0, "the wheel in the feedback")
    position = modules(sensed)[wheel].drive_position
    for _ in range(3):
        sensed.limit(wheel, case["steer_flags"])
        settle(0.02)
    assert modules(sensed).get(wheel) is None or same(
        modules(sensed)[wheel].drive_position, position
    )


@pytest.mark.limit(60)
def test_the_status_bits_of_a_board_show_in_the_flags(sensed):
    wheel = "fl"
    sensed.report(flags={wheel: ["steer_cut"]})
    settle(0.2)
    send(sensed, wheel, FEEDBACK["complete_set"]["wheels"][wheel]["frames"][-1])
    wait_for(lambda: wheel in modules(sensed), 10.0, "the wheel in the feedback")
    assert modules(sensed)[wheel].flags & WheelModuleState.STEER_CUT


@pytest.mark.limit(60)
def test_the_feedback_stops_when_the_states_stop(sensed):
    case = FEEDBACK["silence"]
    sensed.report()
    settle(0.2)
    feed_all(sensed, FEEDBACK["complete_set"]["wheels"])
    wait_for(lambda: set(modules(sensed)) == set(WHEELS), 10.0, "a feedback")
    settle(0.5)  # past source_timeout 0.15 s
    count = sensed.probe.count("mobility/wheel_feedback")
    settle(case["quiet_for"])
    assert sensed.probe.count("mobility/wheel_feedback") == count
