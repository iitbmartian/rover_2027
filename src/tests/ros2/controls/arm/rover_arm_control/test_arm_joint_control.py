"""arm_joint_control turns arm/jog into the four arm command topics in joint mode, and holds the
arm still on an e-stop, a silent jog and in any other mode."""

import pytest
from rover_msgs.msg import ArmCommand, ArmJog, BaseCommand, GripperCommand, WristCommand
from rover_node_kit.node.qos import LATCHED
from rover_test_utils import Probe, settle, wait_for
from std_msgs.msg import Bool, String
from test_arm_mode import build

pytestmark = pytest.mark.ros

TOPICS = {
    "wrist_commands": WristCommand,
    "base_commands": BaseCommand,
    "gripper_commands": GripperCommand,
    "arm_position_commands": ArmCommand,
}


class Operator:
    """The fake neighbours: the arm mode, the e-stop and a jog every 20 ms while `jog` is set."""

    def __init__(self):
        self.probe = Probe("arm_operator")
        self.jog = None
        for topic, message in TOPICS.items():
            self.probe.listen(topic, message)
        self._mode = self.probe.create_publisher(String, "arm/mode", LATCHED)
        self.estop = self.probe.create_publisher(Bool, "safety/estop", 10)
        self._jog = self.probe.create_publisher(ArmJog, "arm/jog", 10)
        self.probe.create_timer(0.02, self._send)

    def mode(self, name):
        self._mode.publish(String(data=name))

    def _send(self):
        if self.jog is not None:
            self._jog.publish(self.jog)

    def last(self, topic):
        found = self.probe.messages(topic, last=1)
        return found[0] if found else None


def jog(**axes):
    return ArmJog(**{name: float(value) for name, value in axes.items()})


def node(**params):
    return build("arm_joint_control", estop_timeout=0.0, **params)


def wrist_is(operator, vel_l, vel_r):
    found = operator.last("wrist_commands")
    return found is not None and (found.vel_l, found.vel_r) == pytest.approx((vel_l, vel_r))


def unlock(operator):
    """The stick at rest in joint mode: the one zero on every topic that unlocks the boards."""
    before = {t: operator.probe.count(t) for t in TOPICS}
    operator.jog = jog()
    wait_for(
        lambda: all(operator.probe.count(t) > n for t, n in before.items()), 10, "the unlock zero"
    )
    return before


def quiet(operator, seconds=0.3):
    """True when no topic gained a message for `seconds`."""
    before = {t: operator.probe.count(t) for t in TOPICS}
    settle(seconds)
    return before == {t: operator.probe.count(t) for t in TOPICS}


def test_a_jog_reaches_the_four_topics_scaled_mixed_and_as_velocities(ros):
    operator = Operator()
    with ros.running(operator.probe, node(arm_ramp=0.0)):
        operator.mode("joint")
        unlock(operator)
        operator.jog = jog(base=1, shoulder=1, elbow=-1, wrist_roll=1, gripper=0.5, gripper_servo=1)
        # top 1.0, 0.1, 0.1, 1.0, 1.0 times arm_speed_scale 0.3; roll turns both wrist motors
        wait_for(lambda: wrist_is(operator, 0.3, 0.3), 10, "the wrist command")
        base = operator.last("base_commands")
        assert (base.velocity, base.velocity_2, base.position) == pytest.approx((0.3, 0.3, 0.0))
        arm = operator.last("arm_position_commands")
        assert not arm.pos_vel
        assert (arm.vel1, arm.vel2) == pytest.approx((0.03, -0.03))
        gripper = operator.last("gripper_commands")
        assert gripper.motor == pytest.approx(0.15)
        assert 0.0 < gripper.servo <= 0.15  # 0.15 per s of servo range, held between jogs
        assert operator.last("wrist_commands").header.stamp.sec > 0


def test_roll_and_pitch_together_never_drive_a_wrist_motor_past_one_alone(ros):
    operator = Operator()
    with ros.running(operator.probe, node(arm_ramp=0.0)):
        operator.mode("joint")
        unlock(operator)
        operator.jog = jog(wrist_roll=1, wrist_pitch=1)
        # roll + pitch is 2 on one motor and 0 on the other; top times scale (0.3) is the most
        wait_for(lambda: wrist_is(operator, 0.3, 0.0), 10, "the wrist command")


def test_an_estop_sends_zeros_with_the_servo_held_and_a_held_jog_waits_for_rest_after_it(ros):
    operator = Operator()
    with ros.running(operator.probe, node(arm_ramp=0.0)):
        operator.mode("joint")
        unlock(operator)
        operator.jog = jog(base=1, gripper_servo=1)
        wait_for(
            lambda: operator.last("gripper_commands")
            and operator.last("gripper_commands").servo > 0.02,
            10,
            "the servo to move",
        )
        operator.estop.publish(Bool(data=True))
        wait_for(
            lambda: wrist_is(operator, 0.0, 0.0) and operator.last("base_commands").velocity == 0.0,
            10,
            "the zero",
        )
        held = operator.last("gripper_commands").servo
        assert held > 0.0
        assert quiet(operator)
        operator.estop.publish(Bool(data=False))
        assert quiet(operator, 0.5)  # the stick is still held: nothing moves after the release
        before = unlock(operator)  # let go
        settle(0.3)
        for topic, count in before.items():  # one zero on every topic, the servo still held
            assert operator.probe.count(topic) == count + 1, topic
        assert wrist_is(operator, 0.0, 0.0)
        base = operator.last("base_commands")
        assert (base.velocity, base.velocity_2) == (0.0, 0.0)
        arm = operator.last("arm_position_commands")
        assert (arm.pos_vel, arm.vel1, arm.vel2) == (False, 0.0, 0.0)
        gripper = operator.last("gripper_commands")
        assert (gripper.motor, gripper.servo) == (0.0, held)
        operator.jog = jog(base=1)
        wait_for(lambda: operator.last("base_commands").velocity > 0.0, 10, "the next jog")


def test_a_silent_jog_ramps_down_with_the_stop_ramp_then_goes_quiet(ros):
    operator = Operator()
    # no ramp up, 0.25 s to stop from full speed at arm_stop_ramp 4
    with ros.running(operator.probe, node(arm_ramp=0.0, arm_speed_scale=1.0)):
        operator.mode("joint")
        unlock(operator)
        operator.jog = jog(base=1)
        wait_for(
            lambda: operator.last("base_commands").velocity == 1.0
            if operator.last("base_commands")
            else False,
            10,
            "full speed",
        )
        operator.jog = None
        start = operator.probe.count("base_commands")
        wait_for(lambda: operator.last("base_commands").velocity == 0.0, 10, "the stop")
        speeds = [m.velocity for m in operator.probe.messages("base_commands")[start:]]
        assert any(0.0 < s < 1.0 for s in speeds)
        assert speeds == sorted(speeds, reverse=True)
        wait_for(lambda: quiet(operator), 10, "the idle zeros to end")


def test_switching_to_ik_sends_one_zero_and_back_in_joint_the_stick_rests_first(ros):
    operator = Operator()
    with ros.running(operator.probe, node(arm_ramp=0.0)):
        operator.mode("joint")
        unlock(operator)
        operator.jog = jog(wrist_pitch=1)
        wait_for(lambda: wrist_is(operator, 0.3, -0.3), 10, "the wrist to move")
        operator.mode("ik")
        wait_for(lambda: wrist_is(operator, 0.0, 0.0), 10, "the zero")
        assert quiet(operator)
        operator.mode("joint")
        assert quiet(operator, 0.5)  # the stick is still held: nothing moves back in joint
        unlock(operator)
        operator.jog = jog(wrist_pitch=1)
        wait_for(lambda: wrist_is(operator, 0.3, -0.3), 10, "the wrist to move again")


def test_without_a_mode_the_arm_holds_still(ros):
    operator = Operator()
    with ros.running(operator.probe, node(arm_ramp=0.0)):
        operator.jog = jog(base=1)
        assert quiet(operator, 0.5)
        assert operator.probe.count("base_commands") == 0
