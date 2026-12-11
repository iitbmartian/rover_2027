"""What each key does in each mode, the contract, and the parameter file."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TwistStamped
from nodes import KEYBOARD_ARGS, joystick, keyboard
from rover_msgs.msg import SteerModes
from rover_msgs.srv import SetSteerMode
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.values.rover_values import RoverValues
from rover_teleop.channels.choice_channel import ChoiceChannel
from rover_teleop.keyboard.keyboard_node import KeyboardNode
from rover_teleop.keyboard.terminal_teleop import TerminalTeleop
from rover_test_utils import (
    Probe,
    contract_problems,
    load_contract,
    unknown_parameters,
    wait_for,
    yaml_parameters,
)
from rover_test_utils.steer_mode import OfferedModes
from sensor_msgs.msg import Joy
from std_msgs.msg import Float64, String

pytestmark = pytest.mark.ros

COMMON = ("names.yaml", "operator.yaml", "contexts/drive.yaml")
FILES = {
    "keyboard": (*COMMON, "devices/keyboard.yaml"),
    "joystick": (*COMMON, "devices/xbox.yaml"),
}
# declared by one front end of the keyboard only, which a plain KeyboardNode is not
FRONT_END_ONLY = {"key_release_debounce_ms", "hold_time"}

SHARE = Path(get_package_share_directory("rover_teleop"))


def drive_once(ros, mode, fwd, turn, boost=False):
    probe, core = Probe("teleop_probe"), keyboard()
    probe.listen("cmd_vel_teleop", TwistStamped)
    with ros.running(probe, core):
        OfferedModes.teach(core, mode)
        probe.create_timer(0.05, lambda: core.drive(fwd, turn, boost))
        return probe.wait_for_messages("cmd_vel_teleop", 3)[-1].twist


@pytest.mark.parametrize(
    "mode,linear_x,linear_y,angular_z",
    [
        ("ackermann", 0.6, 0.0, 1.0),  # max_speed 0.6, max_yaw_rate 1.0
        ("crab", 0.6, 0.6, 0.0),
        ("spot", 0.0, 0.0, 0.7854),
        ("explicit", 0.6, 0.0, 0.0),  # the rate goes on its own topic
    ],
)
def test_forward_and_left_in_each_mode(ros, mode, linear_x, linear_y, angular_z):
    twist = drive_once(ros, mode, 1.0, 1.0)
    assert (twist.linear.x, twist.linear.y, twist.angular.z) == pytest.approx(
        (linear_x, linear_y, angular_z)
    )


@pytest.mark.parametrize(
    "mode,linear_y,angular_z",
    [
        ("ackermann", 0.0, -1.0),  # S and A: the rear swings left, as a car reversing left
        ("crab", 0.6, 0.0),
        ("spot", 0.0, 0.7854),
    ],
)
def test_back_and_left_in_each_mode(ros, mode, linear_y, angular_z):
    twist = drive_once(ros, mode, -1.0, 1.0)
    assert (twist.linear.y, twist.angular.z) == pytest.approx((linear_y, angular_z))


def test_explicit_mode_sends_the_steering_rate_on_its_own_topic(ros):
    probe, core = Probe("rate_probe"), keyboard()
    probe.listen("mobility/steer_rate_cmd", Float64)
    with ros.running(probe, core):
        OfferedModes.teach(core, "explicit")
        probe.create_timer(0.05, lambda: core.drive(0.0, 1.0, True))
        rate = probe.wait_for_messages("mobility/steer_rate_cmd", 3)[-1].data
    assert rate == pytest.approx(0.2618)  # boost does not touch it


def test_the_number_keys_pick_a_mode_only_in_the_drive_context(ros):
    core = keyboard()
    asked = []
    core.request_mode = asked.append
    try:
        OfferedModes.teach(core, "ackermann")
        assert core.mode_of_key("2") == "crab"
        core.toggle_context()  # the arm
        assert core.mode_of_key("2") is None
        core.toggle_context()  # the drive again
        assert core.mode_of_key("2") == "crab"
    finally:
        core.destroy_node()


def test_the_terminal_ignores_a_number_key_in_the_arm_context(ros):
    node = TerminalTeleop(cli_args=KEYBOARD_ARGS)
    asked = []
    node.request_mode = asked.append
    try:
        OfferedModes.teach(node, "ackermann")
        node.toggle_context()
        node.press("2")
        assert asked == []
        node.toggle_context()
        node.press("2")
        assert asked == ["crab"]
    finally:
        node.destroy_node()


def test_the_node_matches_its_contract(ros):
    watcher, core = Probe("contract_watcher"), keyboard()
    watcher.create_publisher(String, "mobility/steer_mode", LATCHED)
    watcher.create_publisher(SteerModes, "mobility/steer_modes", LATCHED)
    watcher.create_publisher(Float64, "mobility/steer_aim", 10)
    watcher.create_publisher(Joy, "joy", 10)
    joy = joystick()
    with ros.running(watcher, core, joy):
        contract = load_contract(SHARE / "contract.yaml")
        names = [core.get_name(), joy.get_name()]
        assert contract_problems(watcher, contract, names, timeout=10) == []


@pytest.mark.parametrize("front_end,make", [("keyboard", keyboard), ("joystick", joystick)])
def test_every_key_of_the_parameter_files_is_declared(ros, front_end, make):
    core = make()
    try:
        params = {}
        for name in FILES[front_end]:
            params.update(yaml_parameters(SHARE / "config" / name, core.get_name()))
        assert params
        assert set(unknown_parameters(core, params)) <= FRONT_END_ONLY
    finally:
        core.destroy_node()


def test_a_node_without_its_files_stops_and_names_the_parameter_and_the_files(ros):
    with pytest.raises(ValueError, match="cmd_topic.*config files of rover_teleop"):
        KeyboardNode()


def test_the_limits_come_from_limits_yaml_alone(ros):
    core = keyboard()
    try:
        for name in ("max_speed", "max_yaw_rate", "max_spin_rate"):
            assert core.get_parameter(name).value == RoverValues.limits()[name]
    finally:
        core.destroy_node()


class FakeMobility(Probe):
    """Serves mobility/set_steer_mode, answers as told, and publishes the modes on offer."""

    def __init__(self, accept=True):
        super().__init__("fake_mobility")
        self.asked = []
        self.accept = accept
        self.create_service(SetSteerMode, "mobility/set_steer_mode", self._serve)
        self.create_publisher(SteerModes, "mobility/steer_modes", LATCHED).publish(
            OfferedModes.message()
        )
        self.state = self.create_publisher(String, "mobility/steer_mode", LATCHED)

    def _serve(self, request, response):
        self.asked.append(request.mode)
        response.success = self.accept
        response.message = "ok" if self.accept else "unknown steer mode"
        return response


def test_a_mode_key_calls_the_service_with_a_mode_of_the_published_list(ros):
    mobility, core = FakeMobility(), keyboard()
    with ros.running(mobility, core):
        wait_for(lambda: core.modes.names, 10, "the list of modes")
        assert core.modes.names == ("ackermann", "crab", "spot", "explicit")

        def pressed():
            core.request_mode(core.mode_of_key("2"))
            return bool(mobility.asked)

        wait_for(pressed, 10, "the service call")
        assert mobility.asked[0] == "crab"
        assert core.mode == ""  # the mode in use is what mobility reports, not what was asked


def test_the_mode_in_use_is_the_one_mobility_reports(ros):
    mobility, core = FakeMobility(), keyboard()
    with ros.running(mobility, core):
        wait_for(lambda: core.modes.names, 10, "the list of modes")
        mobility.state.publish(String(data="crab"))
        wait_for(lambda: core.mode == "crab", 10, "the reported mode")
        assert core.gains()[1].limit == "max_speed"  # sideways speed is the crab role of linear y


def test_a_refusal_reaches_the_teleop_with_its_reason(ros):
    mobility, core = FakeMobility(accept=False), keyboard()
    answers = []
    channel = ChoiceChannel(
        core, "mobility/set_steer_mode", lambda ok, msg: answers.append((ok, msg))
    )
    with ros.running(mobility, core):

        def asked():
            channel.choose("fly")
            return bool(answers)

        wait_for(asked, 10, "the refusal")
    assert answers[0] == (False, "unknown steer mode")


def test_a_teleop_does_not_drive_before_it_knows_the_mode(ros):
    core = keyboard()
    try:
        assert all(not gain.limit for gain in core.gains())
    finally:
        core.destroy_node()


def test_a_held_key_ramps_up_and_down_and_space_stops_at_once(ros):
    core = keyboard(ramped=True)
    OfferedModes.teach(core, "ackermann")
    sent = []
    core.motion.send = lambda twist: sent.append(twist.linear.x)

    def ticks(count, fwd):
        for _ in range(count):
            core.drive(fwd, 0.0, False)
        return sent[-1]

    assert ticks(1, 1.0) == pytest.approx(1.0 * core.dt)  # accel 1.0 m/s^2
    assert ticks(60, 1.0) == pytest.approx(0.6)
    assert ticks(1, 0.0) == pytest.approx(0.6 - 2.0 * core.dt)  # decel 2.0 m/s^2
    assert ticks(60, 1.0) == pytest.approx(0.6)
    core.stop()
    assert ticks(1, 0.0) == 0.0
    core.destroy_node()
