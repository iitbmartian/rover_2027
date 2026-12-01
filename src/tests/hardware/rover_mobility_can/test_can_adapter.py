"""The real rover adapter without can_interfaces (dryrun): feedback, commands, faults, exit."""

import math
import signal
from pathlib import Path
from types import SimpleNamespace

import pytest
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rclpy.parameter import Parameter
from rover_mobility_can.can_adapter_node import CanAdapterNode
from rover_msgs.msg import WheelModuleState
from rover_ros_utils.qos import LATCHED
from rover_test_utils import (
    NodeProcess,
    Probe,
    assert_clean_exit,
    contract_problems,
    load_contract,
    unknown_parameters,
    wait_for,
    yaml_parameters,
)
from std_msgs.msg import Bool

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_mobility_can"))
SCRIPT = str(
    Path(get_package_prefix("rover_mobility_can")) / "lib" / "rover_mobility_can" / "can_adapter"
)
WHEELS = ("fl", "fr", "bl", "br")


def parameters(**values):
    return [Parameter(name, value=value) for name, value in values.items()]


def adapter(**values):
    return CanAdapterNode(parameter_overrides=parameters(backend="dryrun", **values))


class Sink:
    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


def encoder(wheel, mag=64, quad=64, imu=0, drive=1000):
    return SimpleNamespace(
        **{
            f"explicit_mag_{wheel}": mag,
            f"explicit_quad_{wheel}": quad,
            f"explicit_imu_{wheel}": imu,
            f"drive_quad_{wheel}": drive,
        }
    )


def test_counts_become_feedback_and_zeros_at_start_are_ignored(ros):
    node = adapter()
    node.feedback_pub, node.joint_pub = Sink(), Sink()
    try:
        node.on_encoder("fl", encoder("fl", 0, 0, 0, 0))
        node.step()
        assert node.feedback_pub.msgs == []
        node.on_encoder("fl", encoder("fl"))
        node.step()
        module = node.feedback_pub.msgs[-1].modules[0]
        assert module.wheel == "fl"
        assert module.flags & WheelModuleState.STEER_VALID
        assert module.steer_position == pytest.approx(math.pi / 2, abs=1e-6)
    finally:
        node.destroy_node()


def test_commands_follow_the_order_and_the_deadband(ros):
    node = adapter()
    try:
        u = {f"{w}_{k}": 0.0 for w in WHEELS for k in ("steer", "drive")}
        u["fl_drive"], u["br_steer"] = 1.0, -0.5
        drive_dir, drive_pwm, steer_dir, steer_pwm = node.commands(u)
        # order fr, fl, br, bl. 0.9 of 255 is 230, and 0.05 + 0.95 * 0.5 = 0.525 is 134
        assert drive_pwm == [0, 230, 0, 0] and drive_dir == [False, True, False, False]
        assert steer_pwm == [0, 0, 134, 0] and steer_dir == [False] * 4
    finally:
        node.destroy_node()


@pytest.mark.parametrize("bad", [math.nan, math.inf])
def test_an_effort_that_is_not_finite_gives_no_command(ros, bad):
    node = adapter()
    try:
        u = {f"{w}_{k}": bad for w in WHEELS for k in ("steer", "drive")}
        drive_dir, drive_pwm, steer_dir, steer_pwm = node.commands(u)
        assert drive_pwm == [0] * 4 and steer_pwm == [0] * 4
    finally:
        node.destroy_node()


def test_an_e_stop_sent_before_the_start_is_heard(ros):
    probe = Probe("stop_button")
    probe.create_publisher(Bool, "mobility/estop", LATCHED).publish(Bool(data=True))
    with ros.running(probe):
        node = adapter()
        with ros.running(node):
            wait_for(lambda: node.estop, 10, "the earlier e-stop")
            u = {f"{w}_{k}": 1.0 for w in WHEELS for k in ("steer", "drive")}
            assert node.commands(u)[1] != [0] * 4  # braking: the controller decides
            node.estop_brake = False
            assert node.commands(u)[1] == [0] * 4


@pytest.mark.parametrize(
    "name,value",
    [
        ("update_rate", 0.0),
        ("pwm_max", 0),
        ("max_duty", 1.5),
        ("deadband", 1.0),
        ("deadband", math.nan),
        ("command_order", ["fl", "fl", "br", "bl"]),
        ("drive.ticks_per_rev", 0.0),
        ("drive.velocity_window", -0.1),
        ("steer.mag_counts_per_rev", 0.0),
        ("steer.t_motor", 0.0),
        ("wheels.fl.mag_offset", math.nan),
        ("joints.fl_drive.sign", math.nan),
    ],
)
def test_bad_parameters_are_refused_by_name(ros, name, value):
    with pytest.raises(ValueError, match=name.split(".")[-1]):
        adapter(**{name: value})


def test_a_bad_value_cannot_be_set_while_running(ros):
    node = adapter()
    try:
        assert not node.set_parameters(parameters(max_duty=0.5))[0].successful
        assert node.set_parameters(parameters(zero_steer="all"))[0].successful
        assert not node.set_parameters(parameters(zero_steer="left"))[0].successful
    finally:
        node.destroy_node()


def test_the_node_matches_its_contract_without_can_interfaces(ros):
    contract = load_contract(SHARE / "contract.yaml")
    own = {
        side: [e for e in contract[side] if e["topic"].startswith("mobility/")]
        for side in ("subscribes", "publishes")
    }
    watcher, node = Probe("contract_watcher"), adapter()
    with ros.running(watcher, node):
        assert contract_problems(watcher, own, ["can_adapter"], timeout=10) == []


def test_every_key_of_the_settings_file_is_declared(ros):
    node = adapter()
    try:
        params = yaml_parameters(SHARE / "config" / "real.yaml", "can_adapter")
        # joints.<joint>.sign and offset are read as a group by the shared adapter
        mapped = {k for k in params if k.startswith("joints.") and not k.endswith(".deadband")}
        assert mapped and all(k.split(".")[-1] in ("sign", "offset") for k in mapped)
        assert unknown_parameters(node, {k: v for k, v in params.items() if k not in mapped}) == []
    finally:
        node.destroy_node()


@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM])
def test_the_program_exits_cleanly(sig):
    command = [SCRIPT, "--ros-args", "-p", "backend:=dryrun"]
    with NodeProcess(command) as node:
        wait_for(lambda: "drive_command" in node.output(), 40, "the first command")
        code = node.stop(sig)
    assert_clean_exit(code, node.output())
