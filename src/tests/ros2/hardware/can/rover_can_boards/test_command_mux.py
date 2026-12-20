"""The command mux of a board: a fresh Bench command goes to hw/<board>/command and the controls
are dropped, the controls come back after bench_hold, and while safety/brake is engaged the board
gets its stop, whoever commands it. command_source is latched and says who drives the board. A mux
forwards what it is given; the gripper's board node refuses a duty without a servo position. Its
parameters: a live value acts at once, a wrong one is refused and a restart one rebuilds the mux,
which then waits for a zero command. A probe on hw/<board>/command plays the board node."""

import math
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_prefix
from configs_values import CONFIGS
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rover_configs.command_mux_parameters import CommandMuxParameters
from rover_configs.loader import ConfigLoader
from rover_msgs.msg import OdriveBoardCommand, Stm32BoardCommand, Stm32ServoBoardCommand
from rover_test_utils import NodeProcess, Probe, settle, wait_for
from std_msgs.msg import Bool, String

pytestmark = pytest.mark.ros

LATCHED = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
)


KINDS = {"fr": Stm32BoardCommand, "gripper": Stm32ServoBoardCommand, "shoulder": OdriveBoardCommand}


class MuxSide(Probe):
    """The controls, the Bench and the brake in front of the mux of `board`, and the board node
    behind it."""

    def __init__(self, board="fr"):
        super().__init__("command_mux_probe")
        self.board = board
        kind = KINDS[board]
        self.controls = self.create_publisher(kind, f"hw/{board}/controls_command", 10)
        self.bench = self.create_publisher(kind, f"hw/{board}/bench_command", 10)
        self.safety_brake = self.create_publisher(Bool, "safety/brake", LATCHED)
        self.listen(f"hw/{board}/command", kind, 100)
        self.listen(f"hw/{board}/command_source", String, LATCHED)

    def ready(self):
        return (
            self.controls.get_subscription_count() > 0
            and self.bench.get_subscription_count() > 0
            and self.safety_brake.get_subscription_count() > 0
        )

    def brake(self, engaged):
        """Tell the brake and wait until the mux obeys it."""
        self.safety_brake.publish(Bool(data=engaged))
        wait_for(lambda: (self.source() == "brake") is engaged, 5.0, f"the brake {engaged}")

    def duties(self):
        return [m.motor1.duty for m in self.messages(f"hw/{self.board}/command")]

    def velocities(self):
        return [m.input_velocity for m in self.messages(f"hw/{self.board}/command")]

    def set(self, name, value):
        return self.set_parameter_of(f"{self.board}_command_mux", name, value)

    def source(self):
        found = self.messages(f"hw/{self.board}/command_source")
        return found[-1].data if found else None


def duty(value):
    command = Stm32BoardCommand()
    command.motor1.duty = value
    command.motor2.duty = value
    return command


def velocity(value):
    """An axis command that sets the velocity alone."""
    return OdriveBoardCommand(
        requested_state=-1, control_mode=-1, input_mode=-1, input_velocity=value
    )


def mux_argv(folder, board="fr"):
    """The command line of <board>_command_mux with its parameters from rover_configs."""
    name = f"{board}_command_mux"
    parameters = CommandMuxParameters(ConfigLoader(CONFIGS).load(), CONFIGS)
    path = Path(folder) / f"{name}.yaml"
    path.write_text(yaml.safe_dump({name: {"ros__parameters": parameters.nodes()[name]}}))
    program = Path(get_package_prefix("rover_can_boards")) / "lib" / "rover_can_boards"
    executable = str(program / parameters.program_of(board))
    return [executable, "--ros-args", "-r", f"__node:={name}", "--params-file", str(path)]


@pytest.mark.limit(60)
def test_a_fresh_bench_command_wins_and_the_controls_come_back_after_the_hold(ros, tmp_path):
    side = MuxSide()
    with ros.running(side), NodeProcess(mux_argv(tmp_path)) as node:
        wait_for(side.ready, 10.0, "the mux")
        side.controls.publish(duty(0.1))
        wait_for(lambda: side.duties() == [0.1], 5.0, "the controls forwarded")
        wait_for(lambda: side.source() == "controls", 5.0, "the source controls")
        side.bench.publish(duty(0.7))
        wait_for(lambda: side.duties() == [0.1, 0.7], 5.0, "the Bench forwarded")
        wait_for(lambda: side.source() == "bench", 0.4, "the source bench")
        side.controls.publish(duty(0.2))
        settle(0.1)
        assert side.duties() == [0.1, 0.7]  # dropped while the Bench holds the board
        wait_for(lambda: side.source() == "controls", 2.0, "the hand back after bench_hold")
        side.controls.publish(duty(0.3))
        wait_for(lambda: side.duties() == [0.1, 0.7, 0.3], 5.0, "the controls back")
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_the_brake_stops_the_board_at_once_and_for_every_command(ros, tmp_path):
    side = MuxSide()
    with ros.running(side), NodeProcess(mux_argv(tmp_path)) as node:
        wait_for(side.ready, 10.0, "the mux")
        side.bench.publish(duty(0.5))
        wait_for(lambda: side.duties() == [0.5], 5.0, "the Bench forwarded")
        side.brake(True)
        wait_for(lambda: side.duties() == [0.5, 0.0], 5.0, "the stop at the brake")
        settle(0.2)
        assert side.duties() == [0.5, 0.0]  # once, not repeated
        side.bench.publish(duty(0.6))
        wait_for(lambda: side.duties() == [0.5, 0.0, 0.0], 5.0, "the stop for the Bench")
        side.controls.publish(duty(0.7))
        wait_for(lambda: side.duties() == [0.5, 0.0, 0.0, 0.0], 5.0, "the stop for the controls")
        assert side.source() == "brake"
        settle(0.6)  # the Bench went quiet meanwhile
        side.brake(False)
        assert len(side.duties()) == 4  # the release moves nothing
        side.controls.publish(duty(0.3))
        wait_for(lambda: side.duties()[4:] == [0.3], 5.0, "the controls after the release")
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_a_mux_that_starts_while_the_brake_is_engaged_stops_its_board(ros, tmp_path):
    side = MuxSide()
    side.safety_brake.publish(Bool(data=True))  # latched, before the mux runs
    with ros.running(side), NodeProcess(mux_argv(tmp_path)) as node:
        wait_for(lambda: side.source() == "brake", 10.0, "the engaged brake heard")
        wait_for(side.ready, 10.0, "the mux")
        side.controls.publish(duty(0.4))
        wait_for(lambda: len(side.duties()) >= 1, 5.0, "the stop")
        settle(0.2)
        assert set(side.duties()) == {0.0}
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_an_axis_gets_the_zero_velocity_only_after_a_velocity(ros, tmp_path):
    side = MuxSide("shoulder")
    with ros.running(side), NodeProcess(mux_argv(tmp_path, "shoulder")) as node:
        wait_for(side.ready, 10.0, "the mux")
        side.brake(True)
        side.controls.publish(velocity(2.0))
        settle(0.2)
        assert side.velocities() == []  # no velocity went out yet: there is nothing to stop
        side.brake(False)
        side.controls.publish(velocity(3.0))
        wait_for(lambda: side.velocities() == [3.0], 5.0, "the velocity")
        side.brake(True)
        wait_for(lambda: side.velocities() == [3.0, 0.0], 5.0, "the zero velocity at the brake")
        assert node.alive(), node.output()


def position(value):
    """An axis command that sets the position alone."""
    return OdriveBoardCommand(input_velocity=math.nan, input_position=value)


def rest():
    """The request for the idle state, where the mechanical brake of the axis holds."""
    return OdriveBoardCommand(requested_state=1, input_velocity=math.nan, input_position=math.nan)


@pytest.mark.limit(60)
def test_the_brake_stops_an_axis_in_position_and_lets_it_go_to_rest(ros, tmp_path):
    side = MuxSide("shoulder")

    def out():
        return side.messages("hw/shoulder/command")

    with ros.running(side), NodeProcess(mux_argv(tmp_path, "shoulder")) as node:
        wait_for(side.ready, 10.0, "the mux")
        side.controls.publish(position(3.0))
        wait_for(lambda: len(out()) == 1, 5.0, "the position")
        side.brake(True)
        wait_for(lambda: len(out()) == 2, 5.0, "the stop at the brake")
        stop = out()[-1]
        assert (stop.control_mode, stop.input_mode, stop.input_velocity) == (2, 1, 0.0)
        side.controls.publish(position(4.0))
        wait_for(lambda: len(out()) == 3, 5.0, "the stop again")
        assert out()[-1].input_velocity == 0.0
        side.controls.publish(rest())
        wait_for(lambda: len(out()) == 4, 5.0, "the request for rest")
        assert out()[-1].requested_state == 1
        side.controls.publish(position(4.0))  # at rest there is nothing to stop
        settle(0.2)
        assert len(out()) == 4
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_a_new_hold_acts_at_once_and_a_wrong_one_is_refused(ros, tmp_path):
    side = MuxSide()
    with ros.running(side), NodeProcess(mux_argv(tmp_path)) as node:
        wait_for(side.ready, 10.0, "the mux")
        side.controls.publish(duty(0.1))
        wait_for(lambda: side.duties() == [0.1], 5.0, "the controls forwarded")
        for wrong in (0.0, -1.0, math.nan, 60.0):
            answer = side.set("bench_hold", wrong)
            assert not answer.successful and answer.reason.startswith("bench_hold: ")
        assert side.set("bench_hold", 10.0).successful
        side.bench.publish(duty(0.5))
        wait_for(lambda: side.source() == "bench", 5.0, "the Bench")
        settle(1.0)  # twice the hold of the file
        assert side.source() == "bench"
        assert side.set("bench_hold", 0.1).successful  # also for the Bench command held now
        wait_for(lambda: side.source() == "controls", 5.0, "the hand back")
        assert side.duties() == [0.1, 0.5]  # a live value sends nothing
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_an_unknown_name_and_a_wrong_topic_are_refused(ros, tmp_path):
    side = MuxSide()
    with ros.running(side), NodeProcess(mux_argv(tmp_path)) as node:
        wait_for(side.ready, 10.0, "the mux")
        assert not side.set("brake_topic", "hw/fr/brake").successful
        answer = side.set("bench_topic", "hw//bench")
        assert not answer.successful and answer.reason.startswith("bench_topic: ")
        side.bench.publish(duty(0.5))
        wait_for(lambda: side.duties() == [0.5], 5.0, "the Bench on its old topic")
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_a_new_topic_stops_the_board_and_waits_for_a_zero(ros, tmp_path):
    side = MuxSide()
    moved = side.create_publisher(Stm32BoardCommand, "hw/fr/other_controls", 10)
    with ros.running(side), NodeProcess(mux_argv(tmp_path)) as node:
        wait_for(side.ready, 10.0, "the mux")
        side.controls.publish(duty(0.4))
        wait_for(lambda: side.duties() == [0.4], 5.0, "the controls forwarded")
        assert side.set("controls_topic", "hw/fr/other_controls").successful
        wait_for(lambda: side.duties() == [0.4, 0.0], 5.0, "the stop at the restart")
        wait_for(lambda: moved.get_subscription_count() > 0, 5.0, "the new topic")
        wait_for(lambda: side.count_publishers("hw/fr/command") == 1, 5.0, "one command publisher")
        settle(0.3)
        moved.publish(duty(0.4))
        wait_for(lambda: side.duties() == [0.4, 0.0, 0.0], 5.0, "the stop until a zero")
        moved.publish(duty(0.0))
        wait_for(lambda: len(side.duties()) == 4, 5.0, "the zero")
        moved.publish(duty(0.3))
        wait_for(lambda: side.duties()[4:] == [0.3], 5.0, "commands again")
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_the_brake_holds_through_a_restart(ros, tmp_path):
    side = MuxSide()
    with ros.running(side), NodeProcess(mux_argv(tmp_path)) as node:
        wait_for(side.ready, 10.0, "the mux")
        side.brake(True)
        wait_for(lambda: side.duties() == [0.0], 5.0, "the stop at the brake")
        assert side.set("command_depth", 5).successful
        wait_for(lambda: side.duties() == [0.0, 0.0], 5.0, "the stop at the restart")
        wait_for(side.ready, 5.0, "the rebuilt mux")
        settle(0.3)
        side.controls.publish(duty(0.0))
        side.controls.publish(duty(0.4))
        settle(0.5)
        assert set(side.duties()) == {0.0}
        assert side.source() == "brake"
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_the_source_is_none_before_a_command_and_latched_for_a_late_listener(ros, tmp_path):
    side = MuxSide()
    with ros.running(side), NodeProcess(mux_argv(tmp_path)) as node:
        wait_for(side.ready, 10.0, "the mux")
        wait_for(lambda: side.source() == "none", 5.0, "the start source")
        assert side.duties() == []  # the start sends nothing, no zero is awaited
        side.controls.publish(duty(0.4))  # a first command moves the board at once
        wait_for(lambda: side.duties() == [0.4], 5.0, "the first command")
        wait_for(lambda: side.source() == "controls", 5.0, "the source controls")
        late = Probe("late_source_listener")
        late.listen("hw/fr/command_source", String, LATCHED)
        with ros.running(late):
            wait_for(lambda: late.messages("hw/fr/command_source"), 5.0, "the latched source")
            assert late.messages("hw/fr/command_source")[-1].data == "controls"
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_a_gripper_duty_goes_through_as_given_and_the_brake_stops_it_without_a_servo(ros, tmp_path):
    side = MuxSide("gripper")
    command = Stm32ServoBoardCommand()
    command.motor1.duty = 0.5  # no servo position: the board node refuses it, not the mux
    with ros.running(side), NodeProcess(mux_argv(tmp_path, "gripper")) as node:
        wait_for(side.ready, 10.0, "the mux")
        side.controls.publish(command)
        wait_for(lambda: side.duties() == [0.5], 5.0, "the duty forwarded as given")
        assert side.messages("hw/gripper/command")[-1].servo < 0.0
        side.brake(True)
        wait_for(lambda: side.duties() == [0.5, 0.0], 5.0, "the stop at the brake")
        assert side.messages("hw/gripper/command")[-1].servo < 0.0  # the servo holds
        assert node.alive(), node.output()
