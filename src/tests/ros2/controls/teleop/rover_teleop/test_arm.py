"""The arm context: the operator's intent on arm/jog, the switch with the drive, the stops."""

import pytest
from geometry_msgs.msg import TwistStamped
from nodes import joystick, keyboard
from rover_msgs.msg import ArmJog
from rover_node_kit.node.qos import LATCHED
from rover_test_utils import Probe, settle, wait_for
from rover_test_utils.steer_mode import OfferedModes
from sensor_msgs.msg import Joy
from std_msgs.msg import String

pytestmark = pytest.mark.ros

DEADMAN = [0, 0, 0, 0, 1, 0, 0, 0]
CONTEXT_BUTTON = [0, 0, 0, 0, 0, 0, 0, 1]  # button_context of the classic layout
NONE_DOWN = [0] * 8
AXES = ("base", "shoulder", "elbow", "wrist_pitch", "wrist_roll", "gripper", "gripper_servo")


def listener():
    probe = Probe("arm_probe")
    probe.listen("arm/jog", ArmJog)
    probe.listen("cmd_vel_teleop", TwistStamped)
    probe.listen("teleop/context", String, LATCHED)
    return probe


def moved(msg):
    """The axes of an ArmJog that are not zero."""
    return {axis: getattr(msg, axis) for axis in AXES if getattr(msg, axis)}


def stick(shoulder=0.0, buttons=DEADMAN):
    axes = [0.0] * 8
    axes[1] = shoulder  # axis_shoulder of the classic layout, the same index as the drive's vx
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


def test_a_key_moves_the_shoulder_at_full_intent_and_the_drive_stays_quiet(ros):
    probe, core = listener(), keyboard()
    with ros.running(probe, core):
        OfferedModes.teach(core, "ackermann")
        core.toggle_context()
        wait_for(lambda: probe.count("cmd_vel_teleop") >= 1, 5, "the drive stop of the switch")
        drive_before = probe.count("cmd_vel_teleop")
        core.command(set(), False)  # the keys are let go once, which opens the arm
        for _ in range(10):
            core.command({"r", "w"}, False)  # R is a shoulder key and W a drive key
        sent = probe.wait_for_messages("arm/jog", 10)[-1]
        assert moved(sent) == {"shoulder": 1.0} and not sent.brake
        settle(0.3)
        assert probe.count("cmd_vel_teleop") == drive_before


@pytest.mark.parametrize(
    ("key", "intent"),
    [
        ("y", {"wrist_roll": 1.0}),
        ("h", {"wrist_roll": -1.0}),
        ("u", {"wrist_pitch": 1.0}),
        ("j", {"wrist_pitch": -1.0}),
        ("i", {"base": 1.0}),
        ("k", {"base": -1.0}),
        ("r", {"shoulder": 1.0}),
        ("f", {"shoulder": -1.0}),
        ("t", {"elbow": 1.0}),
        ("g", {"elbow": -1.0}),
        ("z", {"gripper": 1.0}),
        ("v", {"gripper": -1.0}),
        ("b", {"gripper_servo": 1.0}),
        ("n", {"gripper_servo": -1.0}),
        ("o", {}),
        ("l", {}),
    ],
)
def test_each_arm_key_moves_its_axis(ros, key, intent):
    core = keyboard()
    try:
        assert {k: v for k, v in core.arm_keys.deflections({key}).items() if v} == intent
    finally:
        core.destroy_node()


def test_the_scale_keys_change_nothing_in_the_arm_and_the_intent_stays_full(ros):
    probe, core = listener(), keyboard()
    with ros.running(probe, core):
        drive_scale = core.scale
        in_arm_keyboard(core)
        core.change_scale(-1)
        for _ in range(5):
            core.command({"r"}, False)
        assert probe.wait_for_messages("arm/jog", 1)[-1].shoulder == 1.0
        core.toggle_context()
        assert core.scale == pytest.approx(drive_scale)


def test_every_key_released_ends_in_zeros_and_then_silence(ros):
    probe, core = listener(), keyboard()
    with ros.running(probe, core):
        in_arm_keyboard(core)
        for _ in range(20):
            core.command({"r"}, False)
        settle(0.2)
        before = probe.count("arm/jog")
        for _ in range(200):
            core.command(set(), False)
        settle(0.3)
        tail = probe.messages("arm/jog")[before:]
        assert tail and moved(tail[-1]) == {}
        count = probe.count("arm/jog")
        for _ in range(20):
            core.command(set(), False)
        settle(0.2)
        assert probe.count("arm/jog") == count


def test_the_e_stop_sends_zero_on_arm_jog(ros):
    probe, core = listener(), keyboard()
    with ros.running(probe, core):
        core.toggle_context()
        core._apply_estop(True)
        for _ in range(20):
            core.command({"r", "t"}, False)
        settle(0.3)
        assert moved(probe.messages("arm/jog")[-1]) == {}


def quiet_arm(core):
    """Move the shoulder, let go and wait until the idle zeros on arm/jog have ended."""
    in_arm_keyboard(core)
    for _ in range(5):
        core.command({"r"}, False)
    for _ in range(50):
        core.command(set(), False)
    settle(0.3)


def test_a_release_sends_a_jog_at_rest_while_the_arm_keys_are_let_go(ros):
    probe, core = listener(), keyboard()
    with ros.running(probe, core):
        quiet_arm(core)
        core._apply_estop(True)
        core._apply_estop(False)  # released between two ticks: arm_joint_control waits for rest
        before = probe.count("arm/jog")
        for _ in range(20):
            core.command(set(), False)
        wait_for(lambda: probe.count("arm/jog") > before, 5, "a jog at rest after the release")
        settle(0.2)
        assert all(moved(m) == {} for m in probe.messages("arm/jog")[before:])


def test_a_release_sends_no_jog_at_rest_while_an_arm_key_is_held(ros):
    probe, core = listener(), keyboard()
    with ros.running(probe, core):
        quiet_arm(core)
        core._apply_estop(True)
        core._apply_estop(False)
        before = probe.count("arm/jog")
        for _ in range(20):
            core.command({"r"}, False)  # held through the release
        wait_for(lambda: probe.count("arm/jog") > before, 5, "the held key")
        settle(0.3)
        tail = probe.messages("arm/jog")[before:]
        assert tail and all(m.shoulder > 0.0 for m in tail)


def test_a_new_arm_mode_sends_a_jog_at_rest(ros):
    probe, core = listener(), keyboard()
    with ros.running(probe, core):
        core.on_arm_mode(String(data="joint"))
        quiet_arm(core)
        before = probe.count("arm/jog")
        core.on_arm_mode(String(data="joint"))  # the same mode again: nothing
        for _ in range(20):
            core.command(set(), False)
        settle(0.3)
        assert probe.count("arm/jog") == before
        core.on_arm_mode(String(data="ik"))
        for _ in range(20):
            core.command(set(), False)
        wait_for(lambda: probe.count("arm/jog") > before, 5, "a jog at rest after the switch")
        assert all(moved(m) == {} for m in probe.messages("arm/jog")[before:])


def test_a_stop_not_sent_sends_zero_with_the_brake(ros):
    probe, core = listener(), keyboard()
    with ros.running(probe, core):
        core.toggle_estop()  # no e-stop service: the stop stays unsent
        assert core.stop_unsent
        for _ in range(5):
            core.send_arm({"shoulder": 1.0}, engaged=True)
        last = probe.wait_for_messages("arm/jog", 1)[-1]
        assert moved(last) == {} and last.brake


def test_a_key_held_over_a_switch_waits_for_a_release(ros):
    probe, core = listener(), keyboard()
    with ros.running(probe, core):
        core.toggle_context()
        for _ in range(10):
            core.command({"r"}, False)  # still held
        settle(0.3)
        assert all(m.shoulder == 0.0 for m in probe.messages("arm/jog"))
        core.command(set(), False)
        for _ in range(10):
            core.command({"r"}, False)
        wait_for(lambda: probe.messages("arm/jog")[-1].shoulder > 0.0, 5, "the arm")


def test_the_context_button_switches_and_the_stick_then_moves_the_arm_only(ros):
    probe, node = listener(), joystick()
    with ros.running(probe, node):
        in_arm(node)
        for _ in range(10):
            node.on_joy(stick(0.0))
            node.tick()
        for _ in range(10):
            node.on_joy(stick(1.0))
            node.tick()
        settle(0.3)
        assert probe.messages("arm/jog")[-1].shoulder == 1.0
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
        assert all(m.shoulder == 0.0 for m in probe.messages("arm/jog"))
        node.on_joy(stick(0.0))
        node.tick()
        for _ in range(10):
            node.on_joy(stick(1.0))
            node.tick()
        settle(0.3)
        assert probe.messages("arm/jog")[-1].shoulder == 1.0


def test_letting_go_of_the_dead_man_sends_zero_with_the_brake(ros):
    probe, node = listener(), joystick()
    with ros.running(probe, node):
        in_arm(node)
        node.tick()  # centred after the switch
        for _ in range(10):
            node.on_joy(stick(1.0))
            node.tick()
        wait_for(lambda: probe.count("arm/jog") >= 11, 5, "the shoulder moving")
        assert probe.messages("arm/jog")[-1].shoulder == 1.0
        node.on_joy(stick(1.0, buttons=NONE_DOWN))
        node.tick()
        wait_for(lambda: probe.messages("arm/jog")[-1].brake, 5, "the brake")
        assert moved(probe.messages("arm/jog")[-1]) == {}


def test_the_arm_brakes_when_the_dead_man_is_let_go(ros):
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
