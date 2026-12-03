"""The sending half of the real rover's drive adapter: commands, e-stop, applied effort, exit."""

import math
import signal
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rclpy.parameter import Parameter
from rover_actuators.drive_actuator_node import DriveActuatorNode
from rover_ros_utils.qos import LATCHED
from rover_ros_utils.topics import JOINTS
from rover_ros_utils.wheels import WHEELS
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

SHARE = Path(get_package_share_directory("rover_actuators"))
SCRIPT = str(
    Path(get_package_prefix("rover_actuators")) / "lib" / "rover_actuators" / "drive_actuator"
)


def parameters(**values):
    return [Parameter(name, value=value) for name, value in values.items()]


def adapter(**values):
    return DriveActuatorNode(parameter_overrides=parameters(backend="dryrun", **values))


class Sink:
    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


def test_commands_follow_the_order_and_the_deadband(ros):
    node = adapter()
    try:
        u = {f"{w}_{k}": 0.0 for w in WHEELS for k in ("steer", "drive")}
        u["fl_drive"], u["br_steer"] = 1.0, -0.5
        drive_dir, drive_pwm, steer_dir, steer_pwm = node.commands(u)
        # order fr, fl, br, bl. 0.9 of 255 is 230, and 0.05 + 0.85 * 0.5 = 0.475 is 121
        assert drive_pwm == [0, 230, 0, 0] and drive_dir == [False, True, False, False]
        assert steer_pwm == [0, 0, 121, 0] and steer_dir == [False] * 4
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


def test_a_motor_wired_the_other_way_round_is_turned_by_cmd_sign(ros):
    node = adapter(**{"joints.fl_drive.cmd_sign": -1.0})
    try:
        u = dict.fromkeys(JOINTS, 0.5)
        drive_dir, drive_pwm, _, _ = node.commands(u)
        assert drive_dir == [True, False, True, True] and drive_pwm == [121] * 4
    finally:
        node.destroy_node()


@pytest.mark.parametrize("brake,expected", [(True, 0.5), (False, 0.0)])
def test_every_send_says_the_applied_effort(ros, brake, expected):
    node = adapter(estop_brake=brake)
    node.applied_pub = Sink()
    try:
        u = dict.fromkeys(JOINTS, 0.5)
        node.on_estop(True)
        node.send(u)
        msg = node.applied_pub.msgs[-1]
        assert list(msg.name) == list(JOINTS) and list(msg.effort) == [expected] * 8
        assert msg.header.stamp.sec > 0
        node.stop_motors()
        assert len(node.applied_pub.msgs) == 4
        assert list(node.applied_pub.msgs[-1].effort) == [0.0] * 8
    finally:
        node.destroy_node()


@pytest.mark.parametrize(
    "name,value",
    [
        ("update_rate", 0.0),
        ("effort_timeout", 0.0),
        ("pwm_max", 0),
        ("pwm_max", 256),  # does not fit the 8 bit pwm field of the wheel boards
        ("max_duty", 1.5),
        ("deadband", 1.0),
        ("deadband", math.nan),
        ("command_order", ["fl", "fl", "br", "bl"]),
        ("joints.fl_drive.cmd_sign", math.nan),
        ("joints.fl_drive.sign", 1.0),  # a setting of the reading half
        ("backend", "can"),
    ],
)
def test_bad_parameters_are_refused_by_name(ros, name, value):
    values = {"backend": "dryrun", name: value}
    with pytest.raises(ValueError, match=name.split(".")[-1]):
        DriveActuatorNode(parameter_overrides=parameters(**values))


def test_a_bad_value_cannot_be_set_while_running(ros):
    node = adapter()
    try:
        assert not node.set_parameters(parameters(max_duty=0.5))[0].successful
        assert not node.set_parameters(parameters(pwm_max=100))[0].successful
    finally:
        node.destroy_node()


def test_the_dry_run_matches_its_part_of_the_contract(ros):
    contract = load_contract(SHARE / "contract.yaml", by="all")
    own = {
        side: [
            e
            for e in contract[side]
            if e["topic"].startswith("mobility/") and e.get("by") == "adapter"
        ]
        for side in ("subscribes", "publishes")
    }
    watcher, node = Probe("contract_watcher"), adapter()
    with ros.running(watcher, node):
        assert contract_problems(watcher, own, ["drive_actuator"], timeout=10) == []


def test_every_key_of_the_settings_file_is_declared(ros):
    node = adapter()
    try:
        params = yaml_parameters(SHARE / "config" / "real_drive.yaml", "drive_actuator")
        # joints.<joint>.cmd_sign is read as a group
        mapped = {k for k in params if k.startswith("joints.")}
        assert mapped and all(k.split(".")[-1] == "cmd_sign" for k in mapped)
        assert unknown_parameters(node, {k: v for k, v in params.items() if k not in mapped}) == []
    finally:
        node.destroy_node()


# a slow machine needs up to READY_WITHIN to start the program and node.stop waits 15 s for the
# exit, so the limit of each case has room for both
READY_WITHIN = 60


@pytest.mark.limit(READY_WITHIN + 30)
@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM])
def test_the_program_exits_cleanly(sig):
    command = [SCRIPT, "--ros-args", "-p", "backend:=dryrun"]
    with NodeProcess(command) as node:
        # the first drive_command line comes from the node's timer, after run_node installed
        # the handlers, so the signal can never arrive before the program is able to stop on it
        wait_for(lambda: "drive_command" in node.output(), READY_WITHIN, "the node to be ready")
        code = node.stop(sig)
    assert_clean_exit(code, node.output())
