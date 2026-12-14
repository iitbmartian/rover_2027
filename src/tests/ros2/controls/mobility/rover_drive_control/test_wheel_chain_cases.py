"""Today's wheel chain on the real rover against the chain cases of support/board_cases/chains.yaml:
mobility/effort_cmd through drive_actuator and the four wheel actuator nodes to the motors frames,
and sensors frames through the four wheel sensor nodes and drive_sensor to mobility/wheel_feedback
and mobility/joint_states."""

import math
import time

import pytest
from board_case_book import case_file, frame_bytes
from rover_actuators.stm32_blackpill.drive_actuator_node import DriveActuatorNode
from rover_configs import ConfigFiles
from rover_msgs.msg import WheelModuleState
from rover_node_kit.values.wheels import WHEELS
from rover_sensors.stm32_blackpill.drive_sensor_node import DriveSensorNode
from rover_test_utils import file_overrides, settle, wait_for
from std_msgs.msg import Bool
from wheel_chain_rig import WheelRig

pytestmark = pytest.mark.ros

CHAINS = case_file("chains")
COMMAND, FEEDBACK = CHAINS["wheel_command"], CHAINS["wheel_feedback"]
FILES = (
    ConfigFiles().path("can/names.yaml"),
    ConfigFiles().path("mobility/board_health.yaml"),
    ConfigFiles().path("mobility/targets/real_drive.yaml"),
)
ZERO = bytes(4)


def duty(text):
    return frame_bytes(text)


def adapter(node_class, name):
    return node_class(parameter_overrides=file_overrides(name, *FILES))


def on_the_bus(rig, expect, timeout=8.0):
    """Wait until every wheel of `expect` is sent that duty, then see that it stays."""
    wait_for(
        lambda: all(rig.last_duty(w) == duty(d) for w, d in expect.items()),
        timeout,
        f"the duties {expect}",
    )
    settle(0.3)
    assert {w: rig.last_duty(w).hex() for w in expect} == {
        w: duty(d).hex() for w, d in expect.items()
    }


@pytest.fixture
def commanded(ros):
    rig = WheelRig()
    node = adapter(DriveActuatorNode, "drive_actuator")
    try:
        with ros.running(rig.probe, node), rig.nodes(actuators=True):
            yield rig
    finally:
        node.destroy_node()


@pytest.mark.parametrize("case", COMMAND["steady"], ids=lambda c: c["id"])
@pytest.mark.limit(90)
def test_an_effort_gives_the_duty_bytes_of_the_book(commanded, case):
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
        lambda: all(len(commanded.tx(w)) >= case["frames_at_least"] for w in WHEELS),
        case["within"] + 4.0,
        f"{case['frames_at_least']} zero frames of each wheel",
    )
    assert all(d == duty(case["expect"]) for w in WHEELS for _, d in commanded.tx(w))


@pytest.mark.limit(60)
def test_one_effort_repeats_and_falls_to_zero_after_the_timeout(commanded):
    case = COMMAND["silence"]
    commanded.effort.publish(commanded.effort_message(case["efforts"]))
    wheel = case["wheel"]
    wait_for(lambda: commanded.last_duty(wheel) == duty(case["expect_while"]), 5.0, "the effort")
    wait_for(lambda: commanded.last_duty(wheel) == duty(case["expect_after"]), 5.0, "the zero")
    frames = [d for _, d in commanded.tx(wheel)]
    assert frames.count(duty(case["expect_while"])) >= case["repeats_at_least"]


@pytest.mark.limit(60)
def test_a_brake_sends_zero_at_once_and_the_effort_returns_after_it(commanded):
    case = COMMAND["brake"]
    commanded.efforts = case["efforts"]
    wheel = case["wheel"]
    wait_for(lambda: commanded.last_duty(wheel) == duty(case["moving"]), 8.0, "the effort")
    start = time.monotonic()
    commanded.brake.publish(Bool(data=True))
    wait_for(lambda: commanded.last_duty(wheel) == duty(case["braked"]), 5.0, "the brake")
    assert time.monotonic() - start < case["within"] + 0.2
    settle(0.3)
    assert commanded.last_duty(wheel) == duty(case["braked"])  # the effort is still published
    commanded.brake.publish(Bool(data=False))
    wait_for(lambda: commanded.last_duty(wheel) == duty(case["released"]), 5.0, "the release")


@pytest.mark.limit(60)
def test_a_board_that_is_not_healthy_is_sent_nothing_and_the_others_still_are(commanded):
    case = COMMAND["board_not_ready"]
    commanded.efforts = case["efforts"]
    on_the_bus(commanded, dict.fromkeys(WHEELS, case["expect"]))
    silent, others = case["silent"], case["others"]
    commanded.report(healthy=others, unhealthy=[silent])
    settle(0.2)
    counts = {w: len(commanded.tx(w)) for w in WHEELS}
    settle(case["quiet_for"])
    assert len(commanded.tx(silent)) == counts[silent]
    assert all(len(commanded.tx(w)) > counts[w] for w in others)
    commanded.report()
    wait_for(lambda: len(commanded.tx(silent)) > counts[silent], 5.0, "the board back")


@pytest.mark.limit(60)
def test_a_new_effort_goes_out_at_once_and_two_are_spaced(commanded):
    case = COMMAND["pacing"]
    wheel, first, second = case["wheel"], case["first"], case["second"]
    settle(0.5)
    sent = commanded.probe.get_clock().now().nanoseconds * 1e-9
    commanded.effort.publish(commanded.effort_message({"fr_drive": first["effort"]}))
    # The zero repeats go out every 10 ms, and an effort that comes less than min_send_interval
    # after one waits for the spacing. Two efforts published together would then give only the
    # newer one, so the second follows once the first is on the bus.
    wait_for(
        lambda: any(t >= sent and d == duty(first["expect"]) for t, d in commanded.tx(wheel)),
        5.0,
        "the first effort",
    )
    commanded.effort.publish(commanded.effort_message({"fr_drive": second["effort"]}))
    wait_for(lambda: commanded.last_duty(wheel) == duty(second["expect"]), 5.0, "the second one")
    frames = [(t, d) for t, d in commanded.tx(wheel) if t >= sent]
    at = {d: t for t, d in reversed(frames)}  # the first frame of each duty
    assert at[duty(first["expect"])] - sent < case["at_once_within"]
    assert at[duty(second["expect"])] - at[duty(first["expect"])] >= case["spacing_at_least"]


@pytest.fixture
def sensed(ros):
    rig = WheelRig()
    node = adapter(DriveSensorNode, "drive_sensor")
    try:
        with ros.running(rig.probe, node), rig.nodes(sensors=True):
            yield rig
    finally:
        node.destroy_node()


def modules(rig):
    """{wheel: module} of the newest feedback, empty before any."""
    found = rig.probe.messages("mobility/wheel_feedback", last=1)
    return {m.wheel: m for m in found[0].modules} if found else {}


def sensors_frame(spec):
    return frame_bytes(spec["data"])


def feed_all(rig, wheels, **kwargs):
    for wheel in WHEELS:
        rig.reply(wheel, kwargs.get("hash_offset", {}).get(wheel, 0))
    now = rig.probe.get_clock().now()
    for wheel, spec in wheels.items():
        age = kwargs.get("age", {}).get(wheel, 0.0)
        rig.board_frame(wheel, 4, sensors_frame(spec), age=age, now=now)


def same(got, want):
    return math.isclose(got, want, rel_tol=1e-3, abs_tol=1e-4)


@pytest.mark.limit(60)
def test_four_ready_wheels_become_one_feedback(sensed):
    wheels = FEEDBACK["complete_set"]["wheels"]
    sensed.report()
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


@pytest.mark.limit(60)
def test_the_rate_window_and_the_wheel_angle_follow_the_stamps(sensed):
    case = FEEDBACK["rates"]
    sensed.report()
    sensed.reply(case["wheel"])
    now = sensed.probe.get_clock().now()
    for frame in case["frames"]:
        sensed.board_frame(case["wheel"], 4, frame_bytes(frame["data"]), frame["age"], now)

    def values():
        found = modules(sensed).get(case["wheel"])
        return found and all(same(getattr(found, k), v) for k, v in case["expect"].items())

    wait_for(values, 10.0, f"the values {case['expect']}")


@pytest.mark.limit(60)
def test_a_gap_longer_than_the_source_timeout_adds_nothing_to_the_wheel_angle(sensed):
    case = FEEDBACK["gap"]
    sensed.report()
    sensed.reply(case["wheel"])
    now = sensed.probe.get_clock().now()
    for frame in case["frames"]:
        sensed.board_frame(case["wheel"], 4, frame_bytes(frame["data"]), frame["age"], now)
    settle(0.05)
    got = modules(sensed)[case["wheel"]]
    assert same(got.drive_position, case["expect"]["drive_position"])
    assert same(got.drive_velocity, case["expect"]["drive_velocity"])


def absent(rig, wheel, others):
    """Wait for a feedback of the other wheels, and see that `wheel` was in none of them."""
    wait_for(lambda: set(others) <= set(modules(rig)), 10.0, f"a feedback of {others}")
    for message in rig.probe.messages("mobility/wheel_feedback"):
        assert wheel not in {m.wheel for m in message.modules}


@pytest.mark.limit(60)
@pytest.mark.parametrize(
    "name", ["not_ready", "unhealthy", "stale_stamp"], ids=["not_ready", "unhealthy", "stale"]
)
def test_a_wheel_that_cannot_be_used_is_not_in_the_feedback(sensed, name):
    case = FEEDBACK[name]
    wheel = case["wheel"]
    wheels = FEEDBACK["complete_set"]["wheels"]
    sensed.report(healthy=[w for w in WHEELS if name != "unhealthy" or w != wheel])
    offset = {wheel: case.get("config_hash_offset", 0)}
    feed_all(sensed, wheels, hash_offset=offset, age={wheel: case.get("age", 0.0)})
    absent(sensed, wheel, [w for w in WHEELS if w != wheel])


@pytest.mark.limit(60)
def test_a_limit_frame_between_two_sensors_frames_shows_in_the_flags(sensed):
    case = FEEDBACK["limit_between_two_sensors_frames"]
    wheel, mask = case["wheel"], WheelModuleState.LIMIT_SWITCH | WheelModuleState.LIMIT_LEFT
    sensed.report()
    sensed.reply(wheel)
    data = frame_bytes(FEEDBACK["complete_set"]["wheels"][wheel]["data"])
    sensed.board_frame(wheel, 4, data)
    wait_for(lambda: wheel in modules(sensed), 10.0, "the wheel in the feedback")
    assert modules(sensed)[wheel].flags & mask == case["flags_before"]
    sensed.board_frame(wheel, 10, frame_bytes(case["limit"]))
    settle(0.05)
    sensed.board_frame(wheel, 4, data)
    wait_for(
        lambda: (
            wheel in modules(sensed) and modules(sensed)[wheel].flags & mask == case["flags_after"]
        ),
        10.0,
        "the limit flags",
    )


@pytest.mark.limit(60)
def test_the_feedback_stops_when_the_frames_stop(sensed):
    case = FEEDBACK["silence"]
    sensed.report()
    feed_all(sensed, FEEDBACK["complete_set"]["wheels"])
    wait_for(lambda: set(modules(sensed)) == set(WHEELS), 10.0, "a feedback")
    settle(0.5)  # past source_timeout 0.15 s
    count = sensed.probe.count("mobility/wheel_feedback")
    settle(case["quiet_for"])
    assert sensed.probe.count("mobility/wheel_feedback") == count
