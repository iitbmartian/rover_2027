"""The arm context: the command topics of rover_actuators, the switch with the drive, the stops."""

import pytest
from geometry_msgs.msg import TwistStamped
from nodes import joystick, keyboard
from rclpy.parameter import Parameter
from rover_msgs.msg import ArmCommand, GripperCommand, WristCommand
from rover_node_kit.node.qos import LATCHED
from rover_test_utils import Probe, settle, wait_for
from rover_test_utils.steer_mode import OfferedModes
from sensor_msgs.msg import Joy
from std_msgs.msg import String

pytestmark = pytest.mark.ros

DEADMAN = [0, 0, 0, 0, 1, 0, 0, 0]
CONTEXT_BUTTON = [0, 0, 0, 0, 0, 0, 0, 1]  # button_context of xbox.yaml
NONE_DOWN = [0] * 8


def listener():
    probe = Probe("arm_probe")
    probe.listen("arm_position_commands", ArmCommand)
    probe.listen("gripper_commands", GripperCommand)
    probe.listen("wrist_commands", WristCommand)
    probe.listen("cmd_vel_teleop", TwistStamped)
    probe.listen("teleop/context", String, LATCHED)
    return probe


def stick(shoulder=0.0, buttons=DEADMAN):
    axes = [0.0] * 8
    axes[1] = shoulder  # axis_shoulder of xbox.yaml, the same index as the drive's vx
    return Joy(axes=axes, buttons=list(buttons))


def in_arm(node):
    """Switch a joystick node to the arm context, as its button does."""
    node.on_joy(stick(buttons=NONE_DOWN))
    node.on_joy(stick(buttons=CONTEXT_BUTTON))
    node.on_joy(stick(buttons=DEADMAN))
    assert node.active_context == "arm"


def in_arm_keyboard(core):
    """Switch a keyboard node to the arm and let go of every key once: the arm waits for that
    before a key moves it (see test_a_key_held_over_a_switch_waits_for_a_release)."""
    core.toggle_context()
    core.command(set(), False)


def test_the_drive_is_in_use_at_start_and_the_context_is_announced_and_latched(ros):
    probe, core = listener(), keyboard()
    with ros.running(probe, core):
        wait_for(lambda: probe.messages("teleop/context"), 5, "the announcement")
        assert [m.data for m in probe.messages("teleop/context")] == ["drive"]
        core.toggle_context()
        wait_for(lambda: probe.count("teleop/context") == 2, 5, "the second announcement")
        assert probe.messages("teleop/context")[-1].data == "arm"


def test_a_key_moves_the_shoulder_in_velocity_control_and_the_drive_stays_quiet(ros):
    probe, core = listener(), keyboard()
    with ros.running(probe, core):
        OfferedModes.teach(core, "ackermann")
        core.toggle_context()
        wait_for(lambda: probe.count("cmd_vel_teleop") >= 1, 5, "the drive stop of the switch")
        drive_before = probe.count("cmd_vel_teleop")
        core.command(set(), False)  # the keys are let go once, which opens the arm
        for _ in range(10):
            core.command({"r", "w"}, False)  # R is a shoulder key and W a drive key
        sent = probe.wait_for_messages("arm_position_commands", 10)[-10:]
        assert all(not m.pos_vel for m in sent)
        assert sent[-1].vel1 > 0.0 and sent[-1].vel2 == 0.0
        settle(0.3)
        assert probe.count("cmd_vel_teleop") == drive_before


def test_the_top_value_is_scaled_by_the_arm_speed_scale_and_the_drive_has_its_own(ros):
    probe, core = listener(), keyboard()
    with ros.running(probe, core):
        in_arm_keyboard(core)
        top = core.get_parameter("top_shoulder").value
        assert core.scale == pytest.approx(core.get_parameter("arm_speed_scale").value)
        for _ in range(200):
            core.command({"r"}, False)
        last = probe.wait_for_messages("arm_position_commands", 1)[-1]
        assert last.vel1 == pytest.approx(top * core.scale)
        core.toggle_context()
        assert core.scale == pytest.approx(core.get_parameter("speed_scale").value)


def test_a_joint_whose_top_value_is_zero_never_moves(ros):
    probe, core = listener(), keyboard()
    with ros.running(probe, core):
        in_arm_keyboard(core)
        assert core.set_parameters([Parameter("top_shoulder", value=0.0)])[0].successful
        for _ in range(20):
            core.command({"r", "t"}, False)
        wait_for(lambda: probe.count("arm_position_commands") >= 1, 5, "a command")
        last = probe.messages("arm_position_commands")[-1]
        assert last.vel1 == 0.0 and last.vel2 > 0.0


def test_every_key_released_ends_in_zeros_and_then_silence(ros):
    probe, core = listener(), keyboard()
    with ros.running(probe, core):
        in_arm_keyboard(core)
        for _ in range(20):
            core.command({"r"}, False)
        settle(0.2)
        before = probe.count("arm_position_commands")
        for _ in range(200):
            core.command(set(), False)
        settle(0.3)
        tail = probe.messages("arm_position_commands")[before:]
        assert tail[-1].vel1 == 0.0
        count = probe.count("arm_position_commands")
        for _ in range(20):
            core.command(set(), False)
        settle(0.2)
        assert probe.count("arm_position_commands") == count


def test_the_gripper_servo_stays_where_it_was_when_everything_stops(ros):
    probe, core = listener(), keyboard()
    with ros.running(probe, core):
        in_arm_keyboard(core)
        for _ in range(100):
            core.command({"b"}, False)  # servo plus
        settle(0.3)
        servo = probe.messages("gripper_commands")[-1].servo
        assert servo > 0.0
        core.send_stop()
        settle(0.3)
        last = probe.messages("gripper_commands")[-1]
        assert (last.motor, last.servo) == (0.0, servo)


def test_the_e_stop_sends_zero_on_the_arm_topics(ros):
    probe, core = listener(), keyboard()
    with ros.running(probe, core):
        core.toggle_context()
        core._apply_estop(True)
        for _ in range(20):
            core.command({"r", "t"}, False)
        settle(0.3)
        last = probe.messages("arm_position_commands")[-1]
        assert (last.vel1, last.vel2) == (0.0, 0.0)


def test_a_key_held_over_a_switch_waits_for_a_release(ros):
    probe, core = listener(), keyboard()
    with ros.running(probe, core):
        core.toggle_context()
        for _ in range(10):
            core.command({"r"}, False)  # still held
        settle(0.3)
        assert all(m.vel1 == 0.0 for m in probe.messages("arm_position_commands"))
        core.command(set(), False)
        for _ in range(10):
            core.command({"r"}, False)
        wait_for(lambda: probe.messages("arm_position_commands")[-1].vel1 > 0.0, 5, "the arm")


def test_the_context_button_switches_and_the_stick_then_moves_the_arm_only(ros):
    probe, node = listener(), joystick()
    with ros.running(probe, node):
        in_arm(node)
        for _ in range(100):
            node.on_joy(stick(0.0))
            node.tick()
        for _ in range(100):
            node.on_joy(stick(1.0))
            node.tick()
        settle(0.3)
        assert probe.messages("arm_position_commands")[-1].vel1 > 0.0
        assert probe.messages("cmd_vel_teleop")[-1].twist.linear.x == 0.0


def test_a_stick_pushed_at_the_switch_waits_to_be_centred(ros):
    probe, node = listener(), joystick()
    with ros.running(probe, node):
        node.on_joy(stick(1.0, buttons=NONE_DOWN))
        node.on_joy(stick(1.0, buttons=CONTEXT_BUTTON))
        for _ in range(20):
            node.on_joy(stick(1.0))
            node.tick()
        settle(0.3)
        assert all(m.vel1 == 0.0 for m in probe.messages("arm_position_commands"))
        node.on_joy(stick(0.0))
        node.tick()
        for _ in range(100):
            node.on_joy(stick(1.0))
            node.tick()
        settle(0.3)
        assert probe.messages("arm_position_commands")[-1].vel1 > 0.0


def test_the_arm_brakes_at_the_stop_ramp_when_the_dead_man_is_let_go(ros):
    node = joystick()
    sent = []
    try:
        in_arm(node)
        node.send_arm = lambda deflections, engaged=True, braking=False: sent.append(
            (dict(deflections), braking)
        )
        for _ in range(50):
            node.on_joy(stick(1.0))
            node.tick()
        node.on_joy(stick(1.0, buttons=NONE_DOWN))
        node.tick()
        assert sent[-1] == ({}, True)
    finally:
        node.destroy_node()


def test_losing_joy_stops_the_arm_without_a_message(ros):
    node = joystick()
    sent = []
    try:
        in_arm(node)
        node.send_arm = lambda deflections, engaged=True, braking=False: sent.append(
            (dict(deflections), braking)
        )
        node.on_joy(stick(1.0))
        node.joy.heard(node.wall_time() - 10.0)
        node.tick()
        assert sent[-1] == ({}, True)
    finally:
        node.destroy_node()


def test_the_mode_button_does_nothing_in_the_arm_context(ros):
    node = joystick()
    asked = []
    node.mode_channel.choose = asked.append
    try:
        OfferedModes.teach(node, "ackermann")
        in_arm(node)
        node.on_joy(stick(buttons=NONE_DOWN))
        node.on_joy(stick(buttons=[1, 0, 0, 0, 0, 0, 0, 0]))
        assert asked == []
    finally:
        node.destroy_node()
