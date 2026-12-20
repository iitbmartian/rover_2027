"""The bench node: a run of bench/run sends its values on hw/<board>/bench_command, then zeros,
then nothing; a cancel stops it the same way; a run that cannot be sent or of an unknown board is
refused with the reason, and no duty or time is limited; bench/stop_all stops every run. Its
parameters: a wrong value is refused, and a new name rebuilds the node once every run ended."""

import math

import pytest
from action_msgs.msg import GoalStatus
from bench_process import BenchProcess
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rover_msgs.action import BenchRun
from rover_msgs.msg import Stm32BoardCommand
from rover_test_utils import Probe, settle, wait_for
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

pytestmark = pytest.mark.ros

BOARD = "fr"
NAN = math.nan
LATCHED = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
)


class BenchSide(Probe):
    """The client of the Bench, and the stand-in for the command mux of fr: a node of that name that
    hears hw/fr/bench_command and says "bench" on hw/fr/command_source while it does."""

    def __init__(self):
        super().__init__(f"{BOARD}_command_mux")
        self.run = ActionClient(self, BenchRun, "bench/run")
        self.brake = self.create_publisher(Bool, "safety/brake", LATCHED)
        self.source = self.create_publisher(String, f"hw/{BOARD}/command_source", LATCHED)
        self.says = ""
        self.follows = True  # False: it hears the Bench but no longer says bench
        self.bench_listener = self.create_subscription(
            Stm32BoardCommand, f"hw/{BOARD}/bench_command", self._heard, 100
        )
        self.feedback = []

    def destroy_node(self):
        """The action client too: it keeps the node alive, and ROS then takes the node of the next
        test, which has the same name, out of the graph in its place."""
        self.run.destroy()
        super().destroy_node()

    def _heard(self, message):
        self.rx[f"hw/{BOARD}/bench_command"].append((0.0, message))
        if self.follows:
            self.say("bench")

    def say(self, who):
        """What hw/fr/command_source says now, once per change."""
        if who != self.says:
            self.says = who
            self.source.publish(String(data=who))

    def stop_listening(self):
        """The mux goes away: nothing hears the Bench any more."""
        self.destroy_subscription(self.bench_listener)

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
    with ros.running(side), BenchProcess.running(tmp_path) as node:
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
def test_a_goal_left_at_its_defaults_for_the_boxes_the_board_lacks_runs(ros, tmp_path):
    side = BenchSide()
    with ros.running(side), BenchProcess.running(tmp_path) as node:
        side.wait_for_bench()
        # what `ros2 action send_goal` sends: input_velocity and the servo stay at their defaults
        goal = BenchRun.Goal(board=BOARD, motor1_duty=0.2, seconds=0.5)
        future = side.run.send_goal_async(goal)
        wait_for(future.done, 5.0, "the goal accepted")
        answer = BenchSide.result(future.result())
        assert (answer.result.outcome, answer.result.reason) == ("finished", "")
        assert 0.2 in side.duties()
        # the same goal with a value for a box that fr lacks is refused with the reason
        wrong = BenchRun.Goal(board=BOARD, motor1_duty=0.2, input_velocity=0.3, seconds=0.5)
        future = side.run.send_goal_async(wrong)
        wait_for(future.done, 5.0, "the goal answered")
        answer = BenchSide.result(future.result())
        assert answer.result.outcome == "refused"
        assert answer.result.reason == "fr has no input_velocity: it has motor1, motor2"
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_a_cancel_stops_the_run_with_zeros(ros, tmp_path):
    side = BenchSide()
    with ros.running(side), BenchProcess.running(tmp_path) as node:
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
def test_a_value_that_cannot_be_sent_is_refused_and_sends_nothing(ros, tmp_path):
    side = BenchSide()
    with ros.running(side), BenchProcess.running(tmp_path) as node:
        side.wait_for_bench()
        answer = BenchSide.result(side.send(motor1=1.5, seconds=1.0))
        assert answer.status == GoalStatus.STATUS_ABORTED
        assert answer.result.outcome == "refused"
        assert answer.result.reason == "motor1 is a duty, -1 to 1"
        settle(0.3)
        assert side.duties() == []
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_a_run_of_a_very_long_time_goes_on_until_it_is_cancelled(ros, tmp_path):
    side = BenchSide()
    with ros.running(side), BenchProcess.running(tmp_path) as node:
        side.wait_for_bench()
        handle = side.send(motor1=1.0, seconds=1e300)
        wait_for(lambda: 1.0 in side.duties(), 5.0, "the run")
        settle(1.0)
        assert 1.0 in side.duties()[-3:]
        cancel = handle.cancel_goal_async()
        wait_for(cancel.done, 5.0, "the cancel")
        answer = BenchSide.result(handle)
        assert answer.result.outcome == "stopped"
        zeros_then_quiet(side, 0)
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_an_unknown_board_is_refused_with_the_known_ones(ros, tmp_path):
    side = BenchSide()
    with ros.running(side), BenchProcess.running(tmp_path) as node:
        side.wait_for_bench()
        answer = BenchSide.result(side.send(board="drill", motor1=0.1))
        assert answer.result.outcome == "refused"
        assert answer.result.reason.startswith("no board drill: the boards are")
        assert "fr" in answer.result.reason
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_a_board_without_a_command_mux_is_refused(ros, tmp_path):
    side = BenchSide()  # it stands in for the mux of fr alone
    with ros.running(side), BenchProcess.running(tmp_path) as node:
        side.wait_for_bench()
        answer = BenchSide.result(side.send(board="fl", motor1=0.1))
        assert answer.result.outcome == "refused"
        assert answer.result.reason.startswith("no command mux of fl listens")
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_a_node_that_only_listens_is_no_command_mux(ros, tmp_path):
    side = BenchSide()  # the mux of fr alone
    echo = Probe("echo")
    echo.listen("hw/fl/bench_command", Stm32BoardCommand, 10)  # like ros2 topic echo
    with ros.running(side), ros.running(echo), BenchProcess.running(tmp_path) as node:
        side.wait_for_bench()
        wait_for(lambda: echo.count_publishers("hw/fl/bench_command") > 0, 10.0, "the topic")
        answer = BenchSide.result(side.send(board="fl", motor1=0.1))
        assert answer.result.outcome == "refused"
        assert answer.result.reason.startswith("no command mux of fl listens")
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_a_run_ends_when_its_mux_stops_listening_and_does_not_come_back(ros, tmp_path):
    side = BenchSide()
    with ros.running(side), BenchProcess.running(tmp_path) as node:
        side.wait_for_bench()
        handle = side.send(motor1=0.2, seconds=30.0)
        wait_for(lambda: 0.2 in side.duties(), 5.0, "the run")
        side.stop_listening()  # the mux is gone, and then comes back
        answer = BenchSide.result(handle, 10.0)
        assert answer.status == GoalStatus.STATUS_ABORTED
        assert answer.result.outcome == "stopped"
        assert answer.result.reason == "the command mux of fr stopped listening"
        side.bench_listener = side.create_subscription(
            Stm32BoardCommand, f"hw/{BOARD}/bench_command", side._heard, 100
        )
        count = len(side.duties())
        settle(1.5)  # the zeros of the end, 25 ticks, then nothing: no run is left to resume
        assert 0.2 not in side.duties()[count:]
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_a_run_ends_when_the_source_stops_saying_bench_for_a_hold(ros, tmp_path):
    side = BenchSide()
    with ros.running(side), BenchProcess.running(tmp_path) as node:
        side.wait_for_bench()
        handle = side.send(motor1=0.2, seconds=30.0)
        wait_for(lambda: side.says == "bench", 5.0, "the source")
        settle(1.0)
        # it said bench for longer than a hold, so the run goes on
        assert handle.status == GoalStatus.STATUS_EXECUTING
        side.follows = False  # still listens, but a controls command took the board
        side.say("controls")
        answer = BenchSide.result(handle, 10.0)
        assert (answer.result.outcome, answer.status) == ("stopped", GoalStatus.STATUS_ABORTED)
        assert answer.result.reason.startswith("the command mux of fr says controls, not bench")
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_an_engaged_brake_refuses_a_run(ros, tmp_path):
    side = BenchSide()
    side.brake.publish(Bool(data=True))  # latched, before the bench runs
    with ros.running(side), BenchProcess.running(tmp_path) as node:
        side.wait_for_bench()
        answer = BenchSide.result(side.send(motor1=0.1))
        assert (answer.result.outcome, answer.result.reason) == ("refused", "the brake is engaged")
        assert side.duties() == []
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_the_brake_ends_a_run_and_its_release_does_not_start_it_again(ros, tmp_path):
    side = BenchSide()
    with ros.running(side), BenchProcess.running(tmp_path) as node:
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
    with ros.running(side), BenchProcess.running(tmp_path) as node:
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
def test_a_value_that_does_not_fit_is_refused_and_the_run_goes_on(ros, tmp_path):
    side = BenchSide()
    with ros.running(side), BenchProcess.running(tmp_path) as node:
        side.wait_for_bench()
        handle = side.send(motor1=0.3, seconds=1.5)
        wait_for(lambda: 0.3 in side.duties(), 5.0, "the run")
        for wrong in (0.0, -1.0, math.nan):
            assert not side.set("tick_period", wrong).successful
        assert not side.set("tick_period", 1.0).successful  # longer than a mux holds the board
        assert not side.set("nothing", 1.0).successful
        assert BenchSide.result(handle).result.outcome == "finished"
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_a_new_name_ends_the_runs_and_serves_the_new_action(ros, tmp_path):
    side = BenchSide()
    with ros.running(side), BenchProcess.running(tmp_path) as node:
        side.wait_for_bench()
        handle = side.send(motor1=0.2, seconds=5.0)
        wait_for(lambda: 0.2 in side.duties(), 5.0, "the run")
        assert side.set("run_action", "bench/other_run").successful
        answer = BenchSide.result(handle)
        assert (answer.result.outcome, answer.result.reason) == ("stopped", "the bench restarted")
        zeros_then_quiet(side, 0)
        side.run.destroy()
        side.run = ActionClient(side, BenchRun, "bench/other_run")
        side.wait_for_bench()
        assert BenchSide.result(side.send(motor1=0.1)).result.outcome == "finished"
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_a_rebuild_that_fails_keeps_the_old_boards(ros, tmp_path):
    side = BenchSide()
    with ros.running(side), BenchProcess.running(tmp_path) as node:
        side.wait_for_bench()
        assert side.set("boards", ["fr", "drill"]).successful  # drill has no form
        wait_for(lambda: "restart failed" in node.output(), 5.0, "the failed rebuild logged")
        assert BenchSide.result(side.send(motor1=0.1)).result.outcome == "finished"
        assert node.alive(), node.output()
