"""The teleop side of the e-stop (requests, following the owner), speed scale and joystick."""

import math
import time

import pytest
from geometry_msgs.msg import TwistStamped
from rclpy.parameter import Parameter
from rover_drive_control.core import TeleopCore
from rover_drive_control.estop_node import EstopNode
from rover_drive_control.joystick import SlewLimiter, TeleopJoy, shape
from rover_node_kit.qos import LATCHED
from rover_node_kit.topics import STATE_SUB
from rover_test_utils import Probe, settle, wait_for
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool

pytestmark = pytest.mark.ros

NAN, INF = float("nan"), float("inf")
HELD = [0, 0, 0, 0, 1, 0]  # the dead man
ESTOP_BUTTON = [0, 1, 0, 0, 0, 0]


class Second(TeleopCore):
    def __init__(self):
        super().__init__("teleop_second")


def listener(name="estop_listener"):
    probe = Probe(name)
    probe.listen("mobility/estop", Bool, STATE_SUB)
    probe.listen("cmd_vel", TwistStamped)
    return probe


HOLDOFF = 0.3


def owner():
    """The node that owns the stop, with a short hold-off to keep the tests quick."""
    given = {"holdoff": HOLDOFF, "start_stopped": False}
    return EstopNode(parameter_overrides=[Parameter(k, value=v) for k, v in given.items()])


def later():
    settle(HOLDOFF + 0.1)


def late_values(ros):
    """What a node that starts now is told."""
    late = Probe("late_node")
    late.listen("mobility/estop", Bool, LATCHED)
    with ros.running(late):
        settle(1.0)
        return {m.data for m in late.messages("mobility/estop")}


def test_a_starting_teleop_publishes_nothing_on_the_estop_or_its_request(ros):
    probe = listener()
    probe.listen("mobility/estop_request", Bool)
    with ros.running(probe):
        with ros.running(TeleopCore(), TeleopJoy()):
            settle(1.5)
        assert probe.messages("mobility/estop") == []
        assert probe.messages("mobility/estop_request") == []


def test_the_teleop_never_publishes_on_the_estop_topic(ros):
    probe, core = listener(), TeleopCore()
    with ros.running(probe, core):
        core.toggle_estop()
        settle(1.5)
        assert probe.messages("mobility/estop") == []


def test_a_starting_teleop_learns_the_stop_and_does_not_release_it(ros):
    probe, core = listener(), TeleopCore()
    estop = EstopNode(parameter_overrides=[Parameter("start_stopped", value=True)])
    with ros.running(probe, estop, core):
        wait_for(lambda: core.estop, 5, "the teleop to learn the stop")
        settle(1.0)
        assert all(m.data for m in probe.messages("mobility/estop"))


def test_a_press_asks_the_owner_and_the_teleop_follows_its_answer(ros):
    probe, core, estop = listener(), TeleopCore(), owner()
    with ros.running(probe, estop, core):
        core.toggle_estop()
        wait_for(lambda: core.estop, 5, "the teleop to follow the stop")
        later()
        core.toggle_estop()
        wait_for(lambda: not core.estop, 5, "the teleop to follow the release")


def test_while_stopped_the_teleop_sends_zero_and_the_owner_repeats_the_stop(ros):
    probe, core, estop = listener(), TeleopCore(), owner()
    with ros.running(probe, estop, core):
        core.toggle_estop()
        wait_for(lambda: core.estop, 5, "the stop")
        core.create_timer(0.05, lambda: core.drive(1.0, 1.0, True))
        settle(1.8)
        t = probe.messages("cmd_vel")[-1].twist
        assert (t.linear.x, t.linear.y, t.angular.z) == (0.0, 0.0, 0.0)
        values = [m.data for m in probe.messages("mobility/estop")]
        assert len(values) >= 3 and values[-1]


def test_a_held_key_or_double_press_does_not_release(ros):
    core, estop = TeleopCore(), owner()
    with ros.running(estop, core):
        for _ in range(5):
            core.toggle_estop()
            settle(0.05)
        wait_for(lambda: core.estop, 5, "the stop")
        for _ in range(3):
            core.toggle_estop()
            settle(0.05)
        settle(0.3)
        assert core.estop and estop.latch.engaged
        later()
        core.toggle_estop()
        wait_for(lambda: not core.estop, 5, "the release")


def test_a_release_by_another_teleop_reaches_the_first(ros):
    probe, first, second, estop = listener(), TeleopCore(), Second(), owner()
    with ros.running(probe, estop, first, second):
        first.toggle_estop()
        wait_for(lambda: second.estop, 5, "the second teleop to hear the stop")
        later()
        second.toggle_estop()
        wait_for(lambda: not first.estop, 5, "the first teleop to follow the release")
        assert not second.estop
        assert late_values(ros) == {False}


def test_speed_scale_changes_the_drive_speed_within_limits(ros):
    probe, core = listener(), TeleopCore()
    with ros.running(probe, core):
        core.change_scale(1)
        assert core.scale == 1.0
        for _ in range(5):
            core.change_scale(-1)
        assert core.scale == pytest.approx(0.5)
        core.drive(1.0, 1.0, False)
        t = probe.wait_for_messages("cmd_vel", 1)[-1].twist
        assert (t.linear.x, t.angular.z) == pytest.approx((0.5, 0.5))
        for _ in range(20):
            core.change_scale(-1)
        assert core.scale == pytest.approx(0.1)


def test_stick_shaping():
    assert shape(0.05, 0.1, 0.5) == 0.0
    assert shape(1.0, 0.1, 0.5) == pytest.approx(1.0)
    assert shape(-1.0, 0.1, 0.0) == pytest.approx(-1.0)
    assert shape(0.55, 0.1, 0.0) == pytest.approx(0.5)
    for bad in (NAN, INF, -INF):
        assert shape(bad, 0.1, 0.3) == 0.0


def test_the_limiter_ramps_and_never_returns_a_non_finite_value():
    limiter = SlewLimiter(1.0, 2.0)
    assert limiter.step(1.0, 0.1) == pytest.approx(0.1)
    for bad in (NAN, INF, -INF):
        assert math.isfinite(limiter.step(bad, 0.1))
    assert limiter.value == 0.0


def joy(axes=(0.0, 0.0, 0.0, 0.0), buttons=HELD):
    return Joy(axes=[float(a) for a in axes], buttons=list(buttons))


def run_joystick(node, msg, seconds):
    for _ in range(int(seconds / node.dt)):
        node.on_joy(msg)
        node.tick()


def driven(ros, msg, mode="ackermann", seconds=3.0, **params):
    """The command after the stick was held for long enough to ramp up."""
    probe, node = listener(), TeleopJoy()
    for name, value in params.items():
        node.settings[name] = value
    with ros.running(probe):
        try:
            wait_for(lambda: node.count_subscribers("cmd_vel") > 0, 5, "a listener")
            if mode != node.mode:
                node.set_mode(mode)
            run_joystick(node, msg, seconds)
            settle(0.3)
            return probe.messages("cmd_vel")[-1].twist
        finally:
            node.destroy_node()


@pytest.mark.parametrize(
    "mode,expected",
    [
        ("ackermann", (0.5, 0.0, 0.5)),
        ("crab", (0.5, 0.5, 0.0)),
        ("spot", (0.0, 0.0, 0.3927)),
        ("explicit", (0.5, 0.0, 0.2618)),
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
    from rclpy.duration import Duration

    node = TeleopJoy()
    sent = []
    node.send = sent.append
    try:
        run_joystick(node, joy((0.0, 1.0, 0.0, 0.0)), 1.0)
        assert sent[-1].linear.x > 0.0
        shift = Duration(seconds=abs(offset))
        now = node.get_clock().now()
        node.last_joy = now - shift if offset < 0 else now + shift
        for _ in range(100):
            node.tick()
        assert sent[-1].linear.x == 0.0
    finally:
        node.destroy_node()


def test_the_estop_button_stops_and_a_later_press_releases(ros):
    node, estop = TeleopJoy(), owner()
    with ros.running(estop, node):
        node.on_joy(joy(buttons=[0] * 6))
        node.on_joy(joy(buttons=ESTOP_BUTTON))
        wait_for(lambda: node.estop, 5, "the stop")
        node.on_joy(joy(buttons=[0] * 6))
        time.sleep(HOLDOFF + 0.1)
        node.on_joy(joy(buttons=ESTOP_BUTTON))
        wait_for(lambda: not node.estop, 5, "the release")


def test_a_button_down_at_start_does_not_release(ros):
    node = TeleopJoy()
    node._apply_estop(True)
    try:
        node.on_joy(joy(buttons=ESTOP_BUTTON))
        assert node.estop
    finally:
        node.destroy_node()


def test_the_mode_button_steps_through_the_modes(ros):
    node = TeleopJoy()
    try:
        seen = []
        for _ in range(4):
            node.on_joy(joy(buttons=[1, 0, 0, 0, 0, 0]))
            node.on_joy(joy(buttons=[0] * 6))
            seen.append(node.mode)
        assert seen == ["crab", "spot", "explicit", "ackermann"]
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
        ("initial_mode", "fly"),
    ],
)
def test_bad_parameters_are_refused(ros, monkeypatch, name, value):
    declare = TeleopJoy.declare_parameter

    def with_bad_value(self, key, default=None, *args, **kwargs):
        return declare(self, key, value if key == name else default, *args, **kwargs)

    monkeypatch.setattr(TeleopJoy, "declare_parameter", with_bad_value)
    with pytest.raises(ValueError):
        TeleopJoy()


def test_a_changed_joystick_setting_is_refused_while_running(ros):
    node = TeleopJoy()
    try:
        result = node.set_parameters([Parameter("deadband", value=0.2)])[0]
        assert not result.successful
    finally:
        node.destroy_node()
