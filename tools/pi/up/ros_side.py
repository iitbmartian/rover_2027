"""The ROS half of rover_up.py: the brake at all times, and the bench while its screen is open."""

import threading
import time
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from bench.bench_names import BenchNames
from bench.board_book import BoardBook
from bench.board_forms import ODRIVE, BoardForms
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rover_msgs.action import BenchRun
from rover_msgs.msg import BoardHeartbeat, OdriveAxisState, Stm32BoardState
from rover_node_kit.node.qos import LATCHED, STATE_SUB
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, Trigger

from params.param_client import ParamClient
from up.bench_session import BenchSession, BenchTimes
from up.drive_session import DriveSession, DriveTimes
from up.nav_side import NavSide

ANSWER_WAIT = 3.0  # s for the brake node to answer
SPINS = 10  # callbacks per round while the bench is open: about 800 messages a second come in
# names: rover_node_kit's brake
BRAKE, BRAKE_REQUEST = "safety/brake", "safety/brake_request"
# a busy link drops old samples instead of queueing them
SAMPLES = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)


class BenchRunHandle:
    """One goal of bench/run, from sending to its result. cancel() works before the node accepts.

    on_feedback(remaining, source) and on_result(outcome, reason) run in the ROS thread.
    """

    def __init__(self, client, goal, on_feedback, on_result):
        self._on_feedback, self._on_result = on_feedback, on_result
        self._goal_handle, self._cancelled = None, False
        message = BenchRun.Goal(board=goal.board, seconds=float(goal.seconds))
        message.motor1_duty = float(goal.motor1_duty)
        message.motor2_duty = float(goal.motor2_duty)
        message.input_velocity = float(goal.input_velocity)
        sent = client.send_goal_async(message, feedback_callback=self._feedback)
        sent.add_done_callback(self._accepted)

    def _feedback(self, message):
        self._on_feedback(float(message.feedback.remaining), message.feedback.source)

    def _accepted(self, future):
        handle = future.result()
        if handle is None or not handle.accepted:
            self._on_result("refused", "the bench node did not take the goal")
            return
        self._goal_handle = handle
        handle.get_result_async().add_done_callback(self._done)
        if self._cancelled:
            handle.cancel_goal_async()

    def _done(self, future):
        answer = future.result()
        if answer.status == GoalStatus.STATUS_CANCELED and not answer.result.outcome:
            self._on_result("stopped", "")
            return
        self._on_result(answer.result.outcome, answer.result.reason)

    def cancel(self):
        """Stop: the node sends zeros, then goes quiet."""
        self._cancelled = True
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()


class BenchLink(Node):
    """The bench node's action and stop service, and the raw state and health of the boards.

    forms: {board: BoardForm}. names: the BenchNames of configs.

    Example:
        link = BenchLink(forms, BenchNames.load(repo / "configs"))
        link.send(BenchGoal.of(forms["br"], {"motor2": 0.2}, 2.0), print, print)
    """

    def __init__(self, forms, names):
        super().__init__("rover_up_bench")
        self.book = BoardBook(forms)
        self._runs = ActionClient(self, BenchRun, names.run_action)
        self._stop_all = self.create_client(Trigger, names.stop_all_service)
        for board, form in forms.items():
            self.create_subscription(
                OdriveAxisState if form.message == ODRIVE else Stm32BoardState,
                names.state_of(board),
                lambda msg, b=board: self.book.take_state(b, msg, time.monotonic()),
                SAMPLES,
            )
            self.create_subscription(
                BoardHeartbeat,
                names.health_of(board),
                lambda msg, b=board: self.book.take_health(b, msg, time.monotonic()),
                LATCHED,
            )

    def problem(self):
        """Why no goal can be sent now, or ""."""
        if not self._runs.server_is_ready():
            return "the bench node is not running: start the stack (rover stack start)"
        return ""

    def send(self, goal, on_feedback, on_result):
        return BenchRunHandle(self._runs, goal, on_feedback, on_result)

    def stop_all(self):
        if self._stop_all.service_is_ready():
            self._stop_all.call_async(Trigger.Request())

    def lines(self, board, now):
        return self.book.lines(board, now)

    def plots(self, board, now):
        return self.book.plots(board, now)

    def take_check(self, board, check, now, problem=""):
        self.book.take_check(board, check, now, problem)


class RosSide:
    """Owns the ROS thread.

    Example:
        ros = RosSide(repo, None, settings, lambda: False)
        ros.request_brake(True)  # "brake engaged"
    """

    def __init__(self, repo: Path, max_duty, settings, joystick):
        """max_duty: the top duty the Bench sends, None for those in configs/bench. settings: the
        target's drive settings file. joystick(): True while it drives."""
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self._executor = SingleThreadedExecutor()
        self._node = rclpy.create_node("rover_up")
        self._brake = None
        for qos in (STATE_SUB, LATCHED):  # latched or live, as BrakeFollower
            self._node.create_subscription(Bool, BRAKE, self._on_brake, qos)
        self._client = self._node.create_client(SetBool, BRAKE_REQUEST)
        self._executor.add_node(self._node)

        forms = BoardForms.load(repo / "configs", max_duty)
        names = BenchNames.load(repo / "configs")

        def make():
            link = BenchLink(forms, names)
            self._executor.add_node(link)
            return link

        def drop(node):
            self._executor.remove_node(node)
            node.destroy_node()

        self.bench = BenchSession(
            forms, make, drop, lambda: self._brake, BenchTimes(), time.monotonic
        )

        def make_teleop():
            from rover_teleop.keyboard.keyboard_node import KeyboardNode
            from rover_teleop.launching.teleop_files import TeleopFiles

            files = TeleopFiles("keyboard").cli_args([str(settings)])
            node = KeyboardNode("teleop_dashboard", cli_args=files)
            self._executor.add_node(node)
            return node

        # the lock is shared: the callbacks of every node run in the one thread below
        self.drive = DriveSession(
            make_teleop, drop, joystick, DriveTimes(), time.monotonic, self.bench.lock
        )
        self.nav = NavSide(self._node, self.bench.lock)
        self.params = ParamClient(self._node, self.bench.lock)
        self._going = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    @property
    def node(self):
        """The rclpy node, for readers that add subscriptions: their callbacks run in this
        thread, under bench.lock."""
        return self._node

    def _on_brake(self, msg):
        self._brake = bool(msg.data)

    @property
    def brake(self):
        """What the brake node says, None when there is none."""
        return self._brake

    def _forget_dead_brake(self):
        """A latched value outlives its node: without one the brake is unknown, not engaged."""
        if self._node.count_publishers(BRAKE) == 0:
            self._brake = None

    def request_brake(self, engage):
        """Ask the brake node and wait for its words; ValueError when it does not do it."""
        if not self._client.service_is_ready():
            raise ValueError("the brake node is not running")
        answered = threading.Event()
        with self.bench.lock:
            future = self._client.call_async(SetBool.Request(data=engage))
        future.add_done_callback(lambda _: answered.set())
        if not answered.wait(ANSWER_WAIT):
            raise ValueError(f"the brake node did not answer within {ANSWER_WAIT:g} s")
        reply = future.result()
        if not reply.success:
            raise ValueError(reply.message or "the brake node refused")
        return reply.message or ("brake engaged" if engage else "brake released")

    def _loop(self):
        next_look = 0.0
        while self._going:
            with self.bench.lock:
                for _ in range(SPINS if self.bench.open else 3):
                    self._executor.spin_once(timeout_sec=0.0)
                now = time.monotonic()
                if now >= next_look:
                    next_look = now + 0.5
                    self._forget_dead_brake()
                self.bench.tick(now)
                self.drive.tick(now)
            time.sleep(0.005)

    def close(self):
        self._going = False
        self._thread.join(2.0)
        self.drive.shut()
        self.bench.shut()
        self._node.destroy_node()
        rclpy.try_shutdown()
