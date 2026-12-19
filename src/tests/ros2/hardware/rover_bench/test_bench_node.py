"""The bench node: a run of bench/run sends its values on hw/<board>/bench_command, then zeros,
then nothing; a cancel stops it the same way; a run over the limit or of an unknown board is
refused with the reason; bench/stop_all stops every run. Its parameters: a limit acts at once, a
wrong value is refused, and a new name rebuilds the node once every run ended."""

import math
from pathlib import Path

import pytest
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix
from configs_values import CONFIGS
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rover_configs.bench_parameters import BenchParameters
from rover_configs.loader import ConfigLoader
from rover_msgs.action import BenchRun
from rover_msgs.msg import Stm32BoardCommand
from rover_test_utils import NodeProcess, Probe, settle, wait_for
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

pytestmark = pytest.mark.ros

BOARD = "fr"
NAN = math.nan
LATCHED = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
)


class BenchSide(Probe):
    """The client of the Bench, and the mux side that hears hw/fr/bench_command."""

    def __init__(self):
        super().__init__("bench_probe")
        self.run = ActionClient(self, BenchRun, "bench/run")
        self.brake = self.create_publisher(Bool, "safety/brake", LATCHED)
        self.listen(f"hw/{BOARD}/bench_command", Stm32BoardCommand, 100)
        self.feedback = []

    def wait_for_bench(self):
        """The action server is up and its commands reach this side: a run is refused before."""
        assert self.run.wait_for_server(timeout_sec=10.0)
        topic = f"hw/{BOARD}/bench_command"
        wait_for(lambda: self.count_publishers(topic) > 0, 10.0, "the Bench's commands")
        settle(0.5)

    def duties(self):
        return [m.motor1.duty for m in self.messages(f"hw/{BOARD}/bench_command")]

    def set(self, name, value):
        return self.set_parameter_of("bench", name, value)

    def send(self, board=BOARD, motor1=NAN, motor2=NAN, speed=NAN, seconds=0.5):
        goal = BenchRun.Goal(
            board=board,
            motor1_duty=float(motor1),
            motor2_duty=float(motor2),
            input_velocity=float(speed),
            seconds=float(seconds),
        )
        future = self.run.send_goal_async(goal, feedback_callback=self.feedback.append)
        wait_for(future.done, 5.0, "the goal accepted")
        return future.result()

    @staticmethod
    def result(handle, timeout=5.0):
        future = handle.get_result_async()
        wait_for(future.done, timeout, "the result")
        return future.result()


def bench_argv(folder):
    """The command line of bench_node with its parameters from rover_configs."""
    values = BenchParameters(ConfigLoader(CONFIGS).load(), CONFIGS).nodes()["bench"]
    path = Path(folder) / "bench.yaml"
    path.write_text(yaml.safe_dump({"bench": {"ros__parameters": values}}))
    executable = Path(get_package_prefix("rover_bench")) / "lib" / "rover_bench" / "bench_node"
    return [str(executable), "--ros-args", "-r", "__node:=bench", "--params-file", str(path)]


def zeros_then_quiet(side, start):
    """After the run's own values, only zeros came, and then nothing more."""
    wait_for(lambda: side.duties()[-1:] == [0.0], 5.0, "the zeros")
    settle(1.0)
    count = len(side.duties())
    settle(0.3)
    assert len(side.duties()) == count  # quiet
    tail = side.duties()[start:]
    first_zero = tail.index(0.0)
    assert set(tail[first_zero:]) == {0.0}
    assert len(tail[first_zero:]) == 25  # zero_frames of configs/bench/boards.yaml


@pytest.mark.limit(60)
def test_a_run_sends_its_duties_then_zeros_then_nothing(ros, tmp_path):
    side = BenchSide()
    with ros.running(side), NodeProcess(bench_argv(tmp_path)) as node:
        side.wait_for_bench()
        handle = side.send(motor1=0.3, motor2=-0.2, seconds=0.5)
        assert handle.accepted
        answer = BenchSide.result(handle)
        assert answer.status == GoalStatus.STATUS_SUCCEEDED
        assert answer.result.outcome == "finished"
        messages = side.messages(f"hw/{BOARD}/bench_command")
        assert messages[0].motor1.duty == 0.3
        assert messages[0].motor2.duty == -0.2
        assert side.feedback and side.feedback[0].feedback.remaining <= 0.5
        zeros_then_quiet(side, 0)
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_a_cancel_stops_the_run_with_zeros(ros, tmp_path):
    side = BenchSide()
    with ros.running(side), NodeProcess(bench_argv(tmp_path)) as node:
        side.wait_for_bench()
        handle = side.send(motor1=0.2, seconds=5.0)
        wait_for(lambda: 0.2 in side.duties(), 5.0, "the run")
        cancel = handle.cancel_goal_async()
        wait_for(cancel.done, 5.0, "the cancel")
        answer = BenchSide.result(handle)
        assert answer.status == GoalStatus.STATUS_CANCELED
        assert answer.result.outcome == "stopped"
        zeros_then_quiet(side, 0)
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_a_run_over_the_limit_is_refused_and_sends_nothing(ros, tmp_path):
    side = BenchSide()
    with ros.running(side), NodeProcess(bench_argv(tmp_path)) as node:
        side.wait_for_bench()
        answer = BenchSide.result(side.send(motor1=0.3, seconds=6.0))
        assert answer.status == GoalStatus.STATUS_ABORTED
        assert answer.result.outcome == "refused"
        assert answer.result.reason == "a run of motor1 lasts at most 5 s"
        settle(0.3)
        assert side.duties() == []
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_an_unknown_board_is_refused_with_the_known_ones(ros, tmp_path):
    side = BenchSide()
    with ros.running(side), NodeProcess(bench_argv(tmp_path)) as node:
        side.wait_for_bench()
        answer = BenchSide.result(side.send(board="drill", motor1=0.1))
        assert answer.result.outcome == "refused"
        assert answer.result.reason.startswith("no board drill: the boards are")
        assert "fr" in answer.result.reason
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_a_board_without_a_command_mux_is_refused(ros, tmp_path):
    side = BenchSide()  # it stands in for the mux of fr alone
    with ros.running(side), NodeProcess(bench_argv(tmp_path)) as node:
        side.wait_for_bench()
        answer = BenchSide.result(side.send(board="fl", motor1=0.1))
        assert answer.result.outcome == "refused"
        assert answer.result.reason.startswith("no command mux of fl listens")
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_an_engaged_brake_refuses_a_run(ros, tmp_path):
    side = BenchSide()
    side.brake.publish(Bool(data=True))  # latched, before the bench runs
    with ros.running(side), NodeProcess(bench_argv(tmp_path)) as node:
        side.wait_for_bench()
        answer = BenchSide.result(side.send(motor1=0.1))
        assert (answer.result.outcome, answer.result.reason) == ("refused", "the brake is engaged")
        assert side.duties() == []
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_the_brake_ends_a_run_and_its_release_does_not_start_it_again(ros, tmp_path):
    side = BenchSide()
    with ros.running(side), NodeProcess(bench_argv(tmp_path)) as node:
        side.wait_for_bench()
        handle = side.send(motor1=0.2, seconds=5.0)
        wait_for(lambda: 0.2 in side.duties(), 5.0, "the run")
        side.brake.publish(Bool(data=True))
        answer = BenchSide.result(handle)
        assert (answer.result.outcome, answer.result.reason) == ("stopped", "the brake was engaged")
        side.brake.publish(Bool(data=False))
        zeros_then_quiet(side, 0)
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_stop_all_stops_a_run(ros, tmp_path):
    side = BenchSide()
    with ros.running(side), NodeProcess(bench_argv(tmp_path)) as node:
        side.wait_for_bench()
        handle = side.send(motor1=0.2, seconds=5.0)
        wait_for(lambda: 0.2 in side.duties(), 5.0, "the run")
        reply = side.call(Trigger, "bench/stop_all", Trigger.Request())
        assert reply.success
        answer = BenchSide.result(handle)
        assert (answer.result.outcome, answer.result.reason) == ("stopped", "stop_all")
        zeros_then_quiet(side, 0)
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_a_lowered_limit_ends_the_run_beyond_it_and_refuses_the_next(ros, tmp_path):
    side = BenchSide()
    with ros.running(side), NodeProcess(bench_argv(tmp_path)) as node:
        side.wait_for_bench()
        handle = side.send(motor1=0.5, seconds=5.0)
        wait_for(lambda: 0.5 in side.duties(), 5.0, "the run")
        assert side.set("fr.motor1.max", 0.4).successful
        answer = BenchSide.result(handle)
        assert answer.result.outcome == "stopped"
        assert answer.result.reason == "its limit was lowered"
        zeros_then_quiet(side, 0)
        answer = BenchSide.result(side.send(motor1=0.5))
        assert answer.result.reason == "motor1 is at most 0.4 duty either way"
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_a_limit_that_does_not_fit_is_refused_and_the_run_goes_on(ros, tmp_path):
    side = BenchSide()
    with ros.running(side), NodeProcess(bench_argv(tmp_path)) as node:
        side.wait_for_bench()
        handle = side.send(motor1=0.3, seconds=1.5)
        wait_for(lambda: 0.3 in side.duties(), 5.0, "the run")
        for wrong in (0.0, -1.0, math.nan, 0.01):  # 0.01 is below the default of the box
            assert not side.set("fr.motor1.max", wrong).successful
        assert not side.set("tick_period", 1.0).successful  # longer than a mux holds the board
        assert not side.set("nothing", 1.0).successful
        assert BenchSide.result(handle).result.outcome == "finished"
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_a_new_name_ends_the_runs_and_serves_the_new_action(ros, tmp_path):
    side = BenchSide()
    with ros.running(side), NodeProcess(bench_argv(tmp_path)) as node:
        side.wait_for_bench()
        handle = side.send(motor1=0.2, seconds=5.0)
        wait_for(lambda: 0.2 in side.duties(), 5.0, "the run")
        assert side.set("run_action", "bench/other_run").successful
        answer = BenchSide.result(handle)
        assert (answer.result.outcome, answer.result.reason) == ("stopped", "the bench restarted")
        zeros_then_quiet(side, 0)
        side.run = ActionClient(side, BenchRun, "bench/other_run")
        side.wait_for_bench()
        assert BenchSide.result(side.send(motor1=0.1)).result.outcome == "finished"
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_a_rebuild_that_fails_keeps_the_old_boards(ros, tmp_path):
    side = BenchSide()
    with ros.running(side), NodeProcess(bench_argv(tmp_path)) as node:
        side.wait_for_bench()
        assert side.set("boards", ["fr", "drill"]).successful  # drill has no form
        wait_for(lambda: "restart failed" in node.output(), 5.0, "the failed rebuild logged")
        assert BenchSide.result(side.send(motor1=0.1)).result.outcome == "finished"
        assert node.alive(), node.output()
