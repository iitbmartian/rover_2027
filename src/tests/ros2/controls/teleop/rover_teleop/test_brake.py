"""The teleop side of the brake (requests, following the owner), speed scale and joystick."""

import time
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TwistStamped
from nodes import JOYSTICK_ARGS, SecondKeyboard, joystick, keyboard
from rclpy.parameter import Parameter
from rover_node_kit.node.qos import LATCHED, STATE_SUB
from rover_teleop.brake.brake_node import BrakeNode
from rover_teleop.mapping.joy_mapper_node import JoyMapperNode
from rover_test_utils import Probe, settle, wait_for
from rover_test_utils.steer_mode import OfferedModes
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool
from std_srvs.srv import SetBool

pytestmark = pytest.mark.ros

NAN, INF = float("nan"), float("inf")
HELD = [0, 0, 0, 0, 1, 0]  # the dead man
BRAKE_BUTTON = [0, 1, 0, 0, 0, 0]


def listener(name="brake_listener"):
    probe = Probe(name)
    probe.listen("safety/brake", Bool, STATE_SUB)
    probe.listen("cmd_vel_teleop", TwistStamped)
    return probe


HOLDOFF = 0.3


class FakeOwner(Probe):
    """Serves safety/brake_request, records every call and answers as told."""

    def __init__(self, success=True, message="ok"):
        super().__init__("fake_brake_owner")
        self.calls = []
        self._answer = (success, message)
        self.create_service(SetBool, "safety/brake_request", self._serve)

    def _serve(self, request, response):
        self.calls.append(request.data)
        response.success, response.message = self._answer
        return response


BRAKE_ARGS = [
    "--ros-args",
    "--params-file",
    str(Path(get_package_share_directory("rover_teleop")) / "config" / "brake.yaml"),
]


def brake_node(given):
    """The brake node with its file, as the launch starts it, and some values of its own."""
    return BrakeNode(
        cli_args=BRAKE_ARGS, parameter_overrides=[Parameter(k, value=v) for k, v in given.items()]
    )


def owner():
    """The node that owns the stop, with a short hold-off to keep the tests quick."""
    given = {"holdoff": HOLDOFF}
    return brake_node(given)


def later():
    settle(HOLDOFF + 0.1)


def late_values(ros):
    """What a node that starts now is told."""
    late = Probe("late_node")
    late.listen("safety/brake", Bool, LATCHED)
    with ros.running(late):
        settle(1.0)
        return {m.data for m in late.messages("safety/brake")}


def test_a_starting_teleop_publishes_nothing_on_the_brake_and_calls_nothing(ros):
    probe, owner_fake = listener(), FakeOwner()
    with ros.running(probe, owner_fake):
        with ros.running(keyboard(), joystick()):
            settle(1.5)
        assert probe.messages("safety/brake") == []
        assert owner_fake.calls == []


def test_a_press_calls_the_service_with_stop_and_a_press_while_stopped_with_release(ros):
    fake, core = FakeOwner(), keyboard()
    with ros.running(fake, core):
        wait_for(core.stop_client._client.service_is_ready, 5, "the service")
        core.toggle_brake()
        wait_for(lambda: fake.calls == [True], 5, "the stop call")
        core._apply_brake(True)  # what the owner's state topic would tell
        core.toggle_brake()
        wait_for(lambda: fake.calls == [True, False], 5, "the release call")


def test_the_brake_button_calls_the_service(ros):
    fake, node = FakeOwner(), joystick()
    with ros.running(fake, node):
        wait_for(node.stop_client._client.service_is_ready, 5, "the service")
        node.on_joy(joy(buttons=[0] * 6))
        node.on_joy(joy(buttons=BRAKE_BUTTON))
        wait_for(lambda: fake.calls == [True], 5, "the stop call")


def test_a_refused_release_is_reported_and_the_teleop_stays_stopped(ros):
    message = "refused: released less than holdoff after the last request"
    fake, core = FakeOwner(success=False, message=message), keyboard()
    answers = []
    core.stop_client._on_answer = lambda ok, text: answers.append((ok, text))
    with ros.running(fake, core):
        wait_for(core.stop_client._client.service_is_ready, 5, "the service")
        core._apply_brake(True)
        core.toggle_brake()
        wait_for(lambda: answers == [(False, message)], 5, "the refusal")
        assert core.brake


def test_a_missing_service_is_reported_without_blocking(ros):
    core = keyboard()
    answers = []
    core.stop_client._on_answer = lambda ok, text: answers.append((ok, text))
    try:
        core.toggle_brake()
        assert len(answers) == 1 and not answers[0][0]
        assert "not available" in answers[0][1]
    finally:
        core.destroy_node()


def test_a_stop_pressed_while_the_service_is_down_is_sent_when_it_comes_up(ros):
    probe, core = listener(), keyboard()
    with ros.running(probe, core):
        core.toggle_brake()
        assert core.stop_unsent  # shown by the front ends as STOP NOT SENT
        mark = probe.count("cmd_vel_teleop")
        core.drive(1.0, 1.0, True)  # a key still held: the outputs stay zero
        settle(0.3)
        moved = [m.twist for m in probe.messages("cmd_vel_teleop")[mark:]]
        assert all((t.linear.x, t.linear.y, t.angular.z) == (0.0, 0.0, 0.0) for t in moved)
        fake = FakeOwner()
        with ros.running(fake):
            wait_for(lambda: fake.calls == [True], 5, "the stop to arrive once the service is up")
            wait_for(lambda: not core.stop_unsent, 5, "the stop to count as sent")
            settle(0.3)
            assert fake.calls == [True]  # answered, so not sent again


def test_a_stop_press_zeroes_the_outputs_at_once(ros):
    probe, core = listener(), keyboard()
    with ros.running(probe, core):
        core.toggle_brake()
        wait_for(lambda: probe.count("cmd_vel_teleop") > 0, 5, "a zero command")
        t = probe.messages("cmd_vel_teleop")[-1].twist
        assert (t.linear.x, t.linear.y, t.angular.z) == (0.0, 0.0, 0.0)


def test_a_release_that_cannot_be_sent_is_not_retried(ros):
    core = keyboard()
    with ros.running(core):
        core._apply_brake(True)
        core.toggle_brake()  # a release, the service is down
        assert not core.stop_unsent
        fake = FakeOwner()
        with ros.running(fake):
            settle(1.0)
            assert fake.calls == []


def test_the_teleop_never_publishes_on_the_brake_topic(ros):
    probe, core = listener(), keyboard()
    with ros.running(probe, core):
        core.toggle_brake()
        settle(1.5)
        assert probe.messages("safety/brake") == []


def test_a_starting_teleop_learns_the_stop_and_does_not_release_it(ros):
    probe, core = listener(), keyboard()
    brake = owner()
    brake.latch.request(True, 0.0)  # a person engaged it before this teleop started
    brake.publish()
    with ros.running(probe, brake, core):
        wait_for(lambda: core.brake, 5, "the teleop to learn the stop")
        settle(1.0)
        assert all(m.data for m in probe.messages("safety/brake"))


def test_a_press_asks_the_owner_and_the_teleop_follows_its_answer(ros):
    probe, core, brake = listener(), keyboard(), owner()
    with ros.running(probe, brake, core):
        core.toggle_brake()
        wait_for(lambda: core.brake, 5, "the teleop to follow the stop")
        later()
        core.toggle_brake()
        wait_for(lambda: not core.brake, 5, "the teleop to follow the release")


def test_while_stopped_the_teleop_sends_zero_and_the_owner_repeats_the_stop(ros):
    probe, core, brake = listener(), keyboard(), owner()
    with ros.running(probe, brake, core):
        core.toggle_brake()
        wait_for(lambda: core.brake, 5, "the stop")
        core.create_timer(0.05, lambda: core.drive(1.0, 1.0, True))
        settle(1.8)
        t = probe.messages("cmd_vel_teleop")[-1].twist
        assert (t.linear.x, t.linear.y, t.angular.z) == (0.0, 0.0, 0.0)
        values = [m.data for m in probe.messages("safety/brake")]
        assert len(values) >= 3 and values[-1]


def test_a_held_key_or_double_press_does_not_release(ros):
    core, brake = keyboard(), owner()
    with ros.running(brake, core):
        for _ in range(5):
            core.toggle_brake()
            settle(0.05)
        wait_for(lambda: core.brake, 5, "the stop")
        for _ in range(3):
            core.toggle_brake()
            settle(0.05)
        settle(0.3)
        assert core.brake and brake.latch.engaged
        later()
        core.toggle_brake()
        wait_for(lambda: not core.brake, 5, "the release")


def test_a_release_by_another_teleop_reaches_the_first(ros):
    probe, first, second, brake = listener(), keyboard(), SecondKeyboard(), owner()
    with ros.running(probe, brake, first, second):
        first.toggle_brake()
        wait_for(lambda: second.brake, 5, "the second teleop to hear the stop")
        later()
        second.toggle_brake()
        wait_for(lambda: not first.brake, 5, "the first teleop to follow the release")
        assert not second.brake
        assert late_values(ros) == {False}


def test_speed_scale_changes_the_drive_speed_within_limits(ros):
    probe, core = listener(), keyboard()
    with ros.running(probe, core):
        OfferedModes.teach(core, "ackermann")  # every output is off until the mode is known
        core.change_scale(1)
        assert core.scale == 1.0
        for _ in range(5):
            core.change_scale(-1)
        assert core.scale == pytest.approx(0.5)
        core.drive(1.0, 1.0, False)
        t = probe.wait_for_messages("cmd_vel_teleop", 1)[-1].twist
        assert (t.linear.x, t.angular.z) == pytest.approx((0.3, 0.5))  # max_speed 0.6
        for _ in range(20):
            core.change_scale(-1)
        assert core.scale == pytest.approx(0.1)


def joy(axes=(0.0, 0.0, 0.0, 0.0), buttons=HELD):
    return Joy(axes=[float(a) for a in axes], buttons=list(buttons))


def run_joystick(node, msg, seconds):
    for _ in range(int(seconds / node.dt)):
        node.on_joy(msg)
        node.tick()


def driven(ros, msg, mode="ackermann", seconds=3.0, **params):
    """The command after the stick was held for long enough to ramp up."""
    probe, node = listener(), joystick()
    for name, value in params.items():
        node.settings[name] = value
    with ros.running(probe):
        try:
            wait_for(lambda: node.count_subscribers("cmd_vel_teleop") > 0, 5, "a listener")
            OfferedModes.teach(node, mode)
            run_joystick(node, msg, seconds)
            settle(0.3)
            return probe.messages("cmd_vel_teleop")[-1].twist
        finally:
            node.destroy_node()


@pytest.mark.parametrize(
    "mode,expected",
    [
        ("ackermann", (0.6, 0.0, 1.0)),  # the full range: max_speed 0.6 and max_yaw_rate 1.0
        ("crab", (0.6, 0.6, 0.0)),
        ("spot", (0.0, 0.0, 0.7854)),  # max_spin_rate
        ("explicit", (0.6, 0.0, 0.0)),  # the rate goes on its own topic
    ],
)
def test_full_stick_in_each_mode(ros, mode, expected):
    t = driven(ros, joy((1.0, 1.0, 0.0, 1.0)), mode)
    assert (t.linear.x, t.linear.y, t.angular.z) == pytest.approx(expected)


@pytest.mark.parametrize(
    "msg",
    [
        joy((NAN, NAN, 0.0, NAN)),
        joy((INF, -INF, 0.0, INF)),
        joy((1.0, 1.0, 0.0, 1.0), buttons=[0] * 6),  # no dead man
        Joy(),
    ],
)
def test_bad_axes_and_a_released_dead_man_give_zero(ros, msg):
    t = driven(ros, msg)
    assert (t.linear.x, t.linear.y, t.angular.z) == (0.0, 0.0, 0.0)


@pytest.mark.parametrize("offset", [-10.0, 10.0])
def test_an_old_or_future_joystick_message_is_not_used(ros, offset):
    node = joystick()
    sent = []
    node.send = lambda twist, engaged=True: sent.append(twist)
    OfferedModes.teach(node, "ackermann")  # every output is off until the mode is known
    try:
        run_joystick(node, joy((0.0, 1.0, 0.0, 0.0)), 1.0)
        assert sent[-1].linear.x > 0.0
        node.joy.heard(node.wall_time() + offset)
        for _ in range(100):
            node.tick()
        assert sent[-1].linear.x == 0.0
    finally:
        node.destroy_node()


def test_the_brake_button_stops_and_a_later_press_releases(ros):
    node, brake = joystick(), owner()
    with ros.running(brake, node):
        node.on_joy(joy(buttons=[0] * 6))
        node.on_joy(joy(buttons=BRAKE_BUTTON))
        wait_for(lambda: node.brake, 5, "the stop")
        node.on_joy(joy(buttons=[0] * 6))
        time.sleep(HOLDOFF + 0.1)
        node.on_joy(joy(buttons=BRAKE_BUTTON))
        wait_for(lambda: not node.brake, 5, "the release")


def test_a_button_down_at_start_does_not_release(ros):
    node = joystick()
    node._apply_brake(True)
    try:
        node.on_joy(joy(buttons=BRAKE_BUTTON))
        assert node.brake
    finally:
        node.destroy_node()


def test_the_mode_button_asks_for_the_next_mode_of_the_list_mobility_published(ros):
    node = joystick()
    asked = []
    node.mode_channel.choose = asked.append
    try:
        node.on_joy(joy(buttons=[0] * 6))  # a button down in the first message is no press
        for current in ("ackermann", "crab", "spot", "explicit"):
            OfferedModes.teach(node, current)
            node.on_joy(joy(buttons=[1, 0, 0, 0, 0, 0]))
            node.on_joy(joy(buttons=[0] * 6))
        assert asked == ["crab", "spot", "explicit", "ackermann"]
        assert node.mode == "explicit"  # only mobility changes the mode in use
    finally:
        node.destroy_node()


@pytest.mark.parametrize(
    "name,value",
    [
        ("deadband", 1.0),
        ("deadband", NAN),
        ("expo", 2.0),
        ("joy_timeout", 0.0),
        ("accel", -1.0),
        ("speed_scale", 0.0),
        ("speed_scale", 1.5),
    ],
)
def test_bad_parameters_are_refused(ros, name, value):
    with pytest.raises(ValueError, match=name):
        JoyMapperNode(cli_args=JOYSTICK_ARGS, parameter_overrides=[Parameter(name, value=value)])


def test_a_joystick_setting_changes_while_running_and_the_ramp_goes_on(ros):
    node = joystick()
    try:
        node.limiters[0].value = 0.3
        assert node.set_parameters([Parameter("deadband", value=0.2)])[0].successful
        assert node.shaper.shape(0.19) == 0.0
        assert node.set_parameters([Parameter("accel", value=0.7)])[0].successful
        assert (node.limiters[0].rate, node.limiters[0].value) == (0.7, 0.3)
    finally:
        node.destroy_node()


def test_a_moved_control_waits_for_a_centred_stick(ros):
    node = joystick()
    try:
        node.enabled, node.targets = True, (1.0, 0.0, 0.0)
        assert node.set_parameters([Parameter("axis_vx", value=4)])[0].successful
        assert node.device.axes["vx"] == 4
        assert not node.enabled and not any(node.targets)
        assert not node.centre.passes(centred=False)  # still pushed: nothing moves
        assert node.centre.passes(centred=True)
    finally:
        node.destroy_node()


@pytest.mark.parametrize(
    "name,value", [("deadband", 1.0), ("expo", 2.0), ("accel", -1.0), ("joy_topic", "other")]
)
def test_a_bad_or_start_only_joystick_change_is_refused(ros, name, value):
    node = joystick()
    try:
        before = dict(node.settings)
        assert not node.set_parameters([Parameter(name, value=value)])[0].successful
        assert node.settings == before
    finally:
        node.destroy_node()
