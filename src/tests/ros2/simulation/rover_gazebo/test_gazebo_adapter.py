"""The Gazebo wheel board emulator: board commands to torques, joints to board states, the 200 ms
timeout, the controller switch and how it leaves."""

import math
import signal
from contextlib import contextmanager
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from controller_manager_msgs.srv import SwitchController
from emulator_side import EmulatorSide
from rclpy.node import Node
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader
from rover_gazebo.drive.gazebo_drive_node import GazeboDriveNode
from rover_gazebo.drive.joint_torques import JointTorques
from rover_node_kit.node.parameters import OVERRIDABLE
from rover_node_kit.values.wheels import WHEELS
from rover_test_utils import (
    NodeProcess,
    Probe,
    assert_clean_exit,
    file_overrides,
    unknown_parameters,
    wait_for,
    yaml_parameters,
)
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_gazebo"))
SCRIPT = str(
    Path(get_package_prefix("rover_gazebo")) / "lib" / "rover_gazebo" / "gazebo_adapter.py"
)
STEER = "steer_pid_controller/commands"
DRIVE = "wheel_pid_controller/commands"
SIM_STEER = ["FLE_joint", "FRE_joint", "BLE_joint", "BRE_joint"]
SIM_DRIVE = ["FLD_joint", "FRD_joint", "BLD_joint", "BRD_joint"]


SETTINGS = SHARE / "config" / "gazebo_drive.yaml"


def parameters(**values):
    return file_overrides("gazebo_adapter", SETTINGS, **values)


def test_names_and_signs_come_from_the_geometry():
    maps = JointTorques.joint_defaults(GeometryLoader.load(GeometryLoader.default_path()))
    assert [maps[f"{w}_steer"]["name"] for w in WHEELS] == SIM_STEER
    assert [maps[f"{w}_drive"]["name"] for w in WHEELS] == SIM_DRIVE
    assert [maps[f"{w}_steer"]["sign"] for w in WHEELS] == [-1, -1, -1, -1]
    assert [maps[f"{w}_drive"]["sign"] for w in WHEELS] == [1, 1, 1, -1]


@contextmanager
def rig(ros, **overrides):
    values = {"switch_controllers": False, **overrides}
    node = GazeboDriveNode(parameter_overrides=parameters(**values))
    side = EmulatorSide("sim_side")
    side.probe.listen(STEER, Float64MultiArray)
    side.probe.listen(DRIVE, Float64MultiArray)
    joints = side.probe.create_publisher(JointState, "gz/joint_states", 10)
    with ros.running(node, side.probe):
        wait_for(lambda: joints.get_subscription_count() and side.peers(), 10, "peers")
        yield node, side, joints


def keep_sending(side, joints, duty, angle=0.5, speed=0.0, turned=0.0):
    def send():
        state = JointState(name=SIM_STEER + SIM_DRIVE)
        state.position = [angle] * 4 + [turned] * 4
        state.velocity = [0.0] * 4 + [speed] * 4
        joints.publish(state)
        side.send(steer=duty, drive=duty)

    return side.probe.create_timer(0.02, send)


def test_four_states_come_from_one_joint_message_in_the_boards_units(ros):
    with rig(ros) as (_node, side, joints):
        keep_sending(side, joints, 0.0, angle=0.5, speed=3.0, turned=1.0)
        wait_for(side.all_states, 10, "a state of every wheel")
        wait_for(side.all_health, 10, "the health of every wheel")
        states = {w: side.states(w)[-1] for w in WHEELS}
        health = {w: side.health(w)[-1] for w in WHEELS}
    # the steering joints of the geometry turn the other way, the wheel of br too
    turn = 2.0 * math.pi
    magnet = round(-0.5 / turn * 4096) % 4096
    assert [states[w].motor1.magnet for w in WHEELS] == [magnet] * 4
    counts = round(1.0 / turn * 10562)
    drive = [states[w].motor2.encoder for w in WHEELS]
    assert drive == [counts, counts, counts, -counts % 65536]
    assert all(s.board == w for w, s in states.items())
    assert all(s.motor2.stamp.sec + s.motor2.stamp.nanosec > 0 for s in states.values())
    assert all(math.isnan(s.motor1.current) and s.motor1.limit1 == 0 for s in states.values())
    assert all(h.ready and h.board == w for w, h in health.items())


def test_torques_follow_the_duties_of_the_boards_and_the_joint_signs(ros):
    with rig(ros) as (_node, side, joints):
        keep_sending(side, joints, 0.5, angle=0.5)
        # the duties of the four boards arrive one after the other
        wait_for(
            lambda: all(side.probe.data(t) and all(side.probe.data(t)[-1]) for t in (STEER, DRIVE)),
            10,
            "torque on every joint",
        )
        steer, drive = side.probe.data(STEER)[-1], side.probe.data(DRIVE)[-1]
    # half duty at standstill is half the stall torque, 44.53 N m steering and 123.89 N m drive
    assert steer == pytest.approx([-22.263916] * 4)
    assert drive == pytest.approx([61.943784, 61.943784, 61.943784, -61.943784])


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
def test_a_duty_that_is_not_finite_gives_no_torque(ros, bad):
    with rig(ros) as (_node, side, joints):
        keep_sending(side, joints, bad)
        wait_for(lambda: side.probe.count(DRIVE) > 20, 10, "commands")
        rows = side.probe.data(STEER) + side.probe.data(DRIVE)
    assert all(v == 0.0 for row in rows for v in row)


def test_a_command_older_than_the_timeout_gives_zero_torque(ros):
    with rig(ros, command_timeout=0.2) as (_node, side, joints):
        timer = keep_sending(side, joints, 0.5)
        wait_for(lambda: side.probe.count(DRIVE) and any(side.probe.data(DRIVE)[-1]), 10, "torque")
        side.probe.destroy_timer(timer)
        wait_for(lambda: side.probe.data(DRIVE)[-1] == [0.0] * 4, 5, "zero torque")


def test_a_joint_value_that_is_not_finite_gives_no_state(ros):
    with rig(ros) as (_node, side, joints):
        keep_sending(side, joints, 0.0, angle=math.nan, speed=math.nan)
        wait_for(lambda: side.probe.count(DRIVE) > 20, 10, "commands")
        assert not any(side.states(w) for w in WHEELS)


@pytest.mark.parametrize("old", ["effort_timeout", "deadband", "max_duty", "source_timeout"])
def test_a_setting_that_moved_to_wheel_boards_is_refused(ros, old):
    with pytest.raises(ValueError, match=f"{old}.*wheel_boards"):
        GazeboDriveNode(parameter_overrides=parameters(**{old: 0.1}))


# its own name, the fake controller manager of conftest.py answers on the usual one
SERVICE = "adapter_test/switch_controller"


class SwitchRecorder(Node):
    def __init__(self):
        super().__init__("switch_recorder")
        self.requests = []
        self.create_service(SwitchController, SERVICE, self.answer)

    def answer(self, request, response):
        self.requests.append(request)
        response.ok = True
        return response


def test_no_torque_until_the_effort_controllers_are_switched_on(ros):
    with rig(ros, switch_controllers=True, switch_service=SERVICE) as (node, side, joints):
        probe = side.probe
        keep_sending(side, joints, 0.5)
        wait_for(lambda: probe.count(DRIVE) > 10, 10, "commands")
        assert all(v == 0.0 for row in probe.data(DRIVE) for v in row)
        manager = SwitchRecorder()
        with ros.running(manager):
            wait_for(lambda: node.switch.active, 10, "the switch")
            wait_for(lambda: any(probe.data(DRIVE)[-1]), 10, "torque")
            request = manager.requests[0]
    assert list(request.activate_controllers) == ["steer_pid_controller", "wheel_pid_controller"]
    assert list(request.deactivate_controllers) == []


@pytest.mark.parametrize(
    "name,value",
    [
        ("update_rate", 0.0),
        ("command_order", ["fl", "fl", "bl", "br"]),
        ("steer_motor.resistance", 0.0),
        ("drive_motor.kt", math.nan),
    ],
)
def test_bad_parameters_are_refused_by_name(ros, name, value):
    with pytest.raises(ValueError, match=name.split(".")[0]):
        GazeboDriveNode(parameter_overrides=parameters(**{name: value}))


def test_every_key_of_the_settings_file_is_declared(ros, monkeypatch):
    # only what the code declares counts, not every key it was given
    monkeypatch.setitem(OVERRIDABLE, "automatically_declare_parameters_from_overrides", False)
    node = GazeboDriveNode(parameter_overrides=parameters())
    try:
        params = yaml_parameters(SETTINGS, "gazebo_adapter")
        node_values = GazeboDriveNode(parameter_overrides=parameters())
        try:
            groups = ("steer_motor.", "drive_motor.")
            plain = {k: v for k, v in params.items() if not k.startswith(groups)}
            assert unknown_parameters(node, plain) == []
            motor_keys = {k.split(".")[1] for k in params if k.startswith(groups)}
            assert motor_keys <= set(vars(node_values.drive_motor))
        finally:
            node_values.destroy_node()
    finally:
        node.destroy_node()


@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM])
def test_the_program_sends_zero_torque_and_exits_cleanly(ros, sig):
    probe = Probe("sim_side")
    probe.listen(DRIVE, Float64MultiArray, 100)
    command = [SCRIPT, "--ros-args", "--params-file", str(SETTINGS)]
    command += ["-p", "switch_controllers:=false"]
    with ros.running(probe), NodeProcess(command) as node:
        wait_for(lambda: probe.count(DRIVE) > 5, 40, "commands")
        code = node.stop(sig)
        last = probe.data(DRIVE)[-1]
    assert_clean_exit(code, node.output())
    assert last == [0.0] * 4


def test_a_new_board_command_is_applied_without_waiting_for_the_tick(ros):
    # a tick far too slow to explain the command: only the board command itself can trigger it
    with rig(ros, update_rate=0.1) as (_, side, _joints):
        side.send(0.0, 0.0)
        wait_for(lambda: side.probe.count(DRIVE) >= 1, 5, "a command right after the board command")
