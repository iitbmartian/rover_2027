"""arm_joint_control turns arm/jog into the duty motors and the gripper servo on arm/motor_command
and the two joints on arm/joint_cmd in joint mode, passes the targets of the IK on in ik mode, and
holds the arm still on a brake, a silent jog and in any other mode."""

import math

import pytest
from rover_msgs.msg import ArmJog
from rover_node_kit.node.qos import LATCHED
from rover_test_utils import Probe, settle, wait_for
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from test_arm_mode import build

pytestmark = pytest.mark.ros

TOPICS = {"arm/motor_command": JointState, "arm/joint_cmd": JointState}
MOTORS = ["wrist_l", "wrist_r", "base_1", "base_2", "gripper", "gripper_servo"]
JOINTS = ["shoulder_pitch_joint", "elbow_pitch_joint"]


class Operator:
    """The fake neighbours: the arm mode, the brake and a jog every 20 ms while `jog` is set."""

    def __init__(self):
        self.probe = Probe("arm_operator")
        self.jog = None
        for topic, message in TOPICS.items():
            self.probe.listen(topic, message)
        self._mode = self.probe.create_publisher(String, "arm/mode", LATCHED)
        self.brake = self.probe.create_publisher(Bool, "safety/brake", 10)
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

    def motor(self, name):
        """The newest arm/motor_command value of one motor, None before any."""
        state = self.last("arm/motor_command")
        return None if state is None else state.velocity[MOTORS.index(name)]

    def joint(self, name):
        """The newest speed of the shoulder or the elbow on arm/joint_cmd, None before any."""
        state = self.last("arm/joint_cmd")
        return None if state is None else state.velocity[JOINTS.index(f"{name}_pitch_joint")]


def jog(**axes):
    return ArmJog(**{name: float(value) for name, value in axes.items()})


def node(**params):
    return build("arm_joint_control", **params)


def wrist_is(operator, vel_l, vel_r):
    state = operator.last("arm/motor_command")
    return state is not None and (state.velocity[0], state.velocity[1]) == pytest.approx(
        (vel_l, vel_r)
    )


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


def test_a_jog_reaches_the_motors_scaled_mixed_and_unsigned(ros):
    operator = Operator()
    with ros.running(operator.probe, node(arm_ramp=0.0)):
        operator.mode("joint")
        unlock(operator)
        operator.jog = jog(base=1, shoulder=1, elbow=-1, wrist_roll=1)
        # top 1.0, 0.1, 0.1, 1.0, 1.0 times arm_speed_scale 0.3; roll turns both wrist motors
        wait_for(lambda: wrist_is(operator, 0.3, 0.3), 10, "the wrist command")
        state = operator.last("arm/motor_command")
        assert list(state.name) == MOTORS
        assert list(state.velocity) == pytest.approx(
            [0.3, 0.3, 0.3, 0.3, 0.0, math.nan], nan_ok=True
        )
        assert state.header.stamp.sec > 0
        joints = operator.last("arm/joint_cmd")
        assert list(joints.name) == JOINTS
        assert list(joints.velocity) == pytest.approx([0.03, -0.03])
        assert all(map(math.isnan, joints.position))  # the stick gives speeds, no positions


def test_roll_and_pitch_together_never_drive_a_wrist_motor_past_one_alone(ros):
    operator = Operator()
    with ros.running(operator.probe, node(arm_ramp=0.0)):
        operator.mode("joint")
        unlock(operator)
        operator.jog = jog(wrist_roll=1, wrist_pitch=1)
        # roll + pitch is 2 on one motor and 0 on the other; top times scale (0.3) is the most
        wait_for(lambda: wrist_is(operator, 0.3, 0.0), 10, "the wrist command")


def test_a_brake_sends_zeros_and_a_held_jog_waits_for_rest_after_it(ros):
    operator = Operator()
    with ros.running(operator.probe, node(arm_ramp=0.0)):
        operator.mode("joint")
        unlock(operator)
        operator.jog = jog(base=1)
        wait_for(lambda: (operator.motor("base_1") or 0.0) > 0.0, 10, "the base to move")
        operator.brake.publish(Bool(data=True))
        wait_for(
            lambda: wrist_is(operator, 0.0, 0.0) and operator.motor("base_1") == 0.0, 10, "the zero"
        )
        assert quiet(operator)
        operator.brake.publish(Bool(data=False))
        assert quiet(operator, 0.5)  # the stick is still held: nothing moves after the release
        before = unlock(operator)  # let go
        settle(0.3)
        for topic, count in before.items():  # one zero on every topic
            assert operator.probe.count(topic) == count + 1, topic
        assert wrist_is(operator, 0.0, 0.0)
        assert (operator.motor("base_1"), operator.motor("base_2")) == (0.0, 0.0)
        assert (operator.joint("shoulder"), operator.joint("elbow")) == (0.0, 0.0)
        operator.jog = jog(base=1)
        wait_for(lambda: operator.motor("base_1") > 0.0, 10, "the next jog")


def test_a_silent_jog_ramps_down_with_the_stop_ramp_then_goes_quiet(ros):
    operator = Operator()
    # no ramp up, 0.25 s to stop from full speed at arm_stop_ramp 4
    with ros.running(operator.probe, node(arm_ramp=0.0, arm_speed_scale=1.0)):
        operator.mode("joint")
        unlock(operator)
        operator.jog = jog(base=1)
        wait_for(lambda: operator.motor("base_1") == 1.0, 10, "full speed")
        operator.jog = None
        start = operator.probe.count("arm/motor_command")
        wait_for(lambda: operator.motor("base_1") == 0.0, 10, "the stop")
        speeds = [m.velocity[2] for m in operator.probe.messages("arm/motor_command")[start:]]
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
        assert operator.probe.count("arm/motor_command") == 0


def test_the_targets_of_the_ik_pass_in_ik_mode_alone_and_not_through_the_brake(ros):
    operator = Operator()
    targets = operator.probe.create_publisher(JointState, "arm/joint_targets", 10)
    target = JointState(name=JOINTS, position=[0.1, 0.2], velocity=[0.01, 0.02])
    control = node()
    with ros.running(operator.probe, control):

        def passes():
            before = operator.probe.count("arm/joint_cmd")
            for _ in range(5):
                targets.publish(target)
            settle(0.3)
            return operator.probe.count("arm/joint_cmd") - before

        operator.mode("joint")
        wait_for(lambda: control.mode == "joint", 10, "the mode")
        assert passes() == 0
        operator.mode("ik")
        wait_for(lambda: control.mode == "ik", 10, "the mode")
        assert passes() == 5
        assert list(operator.last("arm/joint_cmd").position) == [0.1, 0.2]
        operator.brake.publish(Bool(data=True))
        wait_for(lambda: control.brake, 10, "the brake")
        assert passes() == 0
        operator.brake.publish(Bool(data=False))
        wait_for(lambda: not control.brake, 10, "the release")
        operator.mode("joint")  # the last target ends here
        wait_for(lambda: operator.joint("elbow") == 0.0, 10, "the zero")
        assert all(map(math.isnan, operator.last("arm/joint_cmd").position))
