"""The ROS node of the Bench pages: what it hears from the boards, and their runs as goals of
bench/run (the node bench of rover_bench sends them to the boards)."""

import math
import time
from dataclasses import dataclass

from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rover_msgs.action import BenchRun
from rover_msgs.msg import (
    BoardHeartbeat,
    OdriveBoardState,
    Stm32BoardState,
    Stm32ServoBoardState,
)
from rover_node_kit.node.qos import LATCHED, STATE_SUB
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from .board_book import BoardBook

# topics: rover_can_boards contract.yaml, configs/mobility/names.yaml
STATE, HEALTH = "hw/{}/state", "hw/{}/health"
JOINTS, EFFORT = "mobility/joint_states", "mobility/effort_cmd"
SETPOINTS, BRAKE = "mobility/wheel_setpoints", "safety/brake"
STATES = {  # the message a board reports with, by the message that commands it
    "stm32": Stm32BoardState,
    "stm32_servo": Stm32ServoBoardState,
    "odrive": OdriveBoardState,
}
GOAL_FIELDS = {"motor1": "motor1_duty", "motor2": "motor2_duty"}  # the others keep their name
# a busy link drops old samples instead of queueing them
SAMPLES = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)


@dataclass(frozen=True)
class BenchNames:
    """How the bench node is reached, and how its runs are kept going.

    Example:
        BenchNames("bench/run", "bench/stop_all", goal=1.0, renew=0.4)
    """

    run: str
    stop_all: str
    goal: float  # s each goal lasts
    renew: float  # s between two goals of one run


class BoardRun:
    """One run as goals of bench/run, each for a short time and sent again before it ends: what is
    not renewed ends by itself. A newer goal of a board takes over from the one before.

    Example:
        going = BoardRun(client, names, form, run)
        going.renew(now)   # often
        going.cancel()
    """

    def __init__(self, client, names, form, run):
        self._client, self._names, self._form, self.run = client, names, form, run
        self._sent = self._covered = -math.inf  # s: the newest goal left, and lasts until
        self._newest = 0
        self._handle = None
        self._over = False
        self.ended = ""  # why the bench node ended or refused it

    def renew(self, now):
        if self._covered >= self.run.ends_at - 1e-3 or now - self._sent < self._names.renew:
            return
        seconds = min(self.run.ends_at - now, self._names.goal)
        self._sent, self._covered = now, now + seconds
        self._newest += 1
        number = self._newest
        future = self._client.send_goal_async(self._goal(seconds))
        future.add_done_callback(lambda done: self._accepted(number, done))

    def _goal(self, seconds):
        goal = BenchRun.Goal(board=self._form.board, seconds=float(seconds))
        goal.motor1_duty = goal.motor2_duty = goal.input_velocity = math.nan  # not given
        for box in self._form.boxes:
            setattr(goal, GOAL_FIELDS.get(box.field, box.field), self.run.values[box.name])
        return goal

    def _accepted(self, number, done):
        handle = done.result()
        if not handle.accepted:
            self._end(number, "the bench node refused the run")
            return
        if self._over:
            handle.cancel_goal_async()
            return
        if number == self._newest:
            self._handle = handle
        handle.get_result_async().add_done_callback(lambda got: self._result(number, got))

    def _result(self, number, done):
        answer = done.result().result
        if answer.outcome != "finished":
            self._end(number, answer.reason or answer.outcome)

    def _end(self, number, why):
        if number == self._newest and not self._over:  # an older goal ends as a newer one starts
            self.ended = why

    def cancel(self):
        """Stop now. A goal still on its way is cancelled once the bench node takes it."""
        self._over = True
        if self._handle is not None:
            self._handle.cancel_goal_async()


class BenchNode(Node):
    """Keeps the newest readings of the boards, and sends their runs, or setpoints of the loops.

    forms: {board: BoardForm}. messages: {board: stm32, stm32_servo or odrive}. names: BenchNames.

    Example:
        node = BenchNode(forms, messages, names)
        node.send({"br": Run({"M1": 0.0, "M2": 0.2}, ends_at, 2.0)}, time.monotonic())
    """

    def __init__(self, forms, messages, names):
        super().__init__("bench_pages")
        self.forms, self._names = forms, names
        self.book = BoardBook(forms)
        self.brake = None  # None: not heard yet
        self.brake_answer = ""
        self._going = {}  # board: BoardRun
        self._client = ActionClient(self, BenchRun, names.run)
        self._stop_client = self.create_client(Trigger, names.stop_all)
        # made with the first setpoint: only looking must not look like a second sender
        self._setpoints = None
        for board in forms:
            self.create_subscription(
                STATES[messages[board]],
                STATE.format(board),
                lambda msg, b=board: self.book.take_state(b, msg, self._now()),
                SAMPLES,
            )
            self.create_subscription(
                BoardHeartbeat,
                HEALTH.format(board),
                lambda msg, b=board: self.book.take_health(b, msg, self._now()),
                LATCHED,
            )
        self.create_subscription(JointState, JOINTS, self._on_joints, SAMPLES)
        self.create_subscription(JointState, EFFORT, self._on_effort, SAMPLES)
        # the brake is latched or live: as rover_node_kit's BrakeFollower, hear both
        self.create_subscription(Bool, BRAKE, self._on_brake, STATE_SUB)
        self.create_subscription(Bool, BRAKE, self._on_brake, LATCHED)

    def destroy_node(self):
        self._client.destroy()
        super().destroy_node()

    @staticmethod
    def _now():
        return time.monotonic()

    def _on_joints(self, msg):
        self.book.take_joints(
            dict(zip(msg.name, msg.position, strict=False)),
            dict(zip(msg.name, msg.velocity, strict=False)),
            self._now(),
        )

    def _on_effort(self, msg):
        self.book.take_effort(dict(zip(msg.name, msg.effort, strict=False)), self._now())

    def _on_brake(self, msg):
        self.brake = bool(msg.data)

    # -- readings --------------------------------------------------------------------------------
    def lines(self, board, now):
        """The readings of a board as text."""
        return self.book.lines(board, now)

    def plots(self, board, now):
        """Up to two readings to draw, as (name, unit, value or None)."""
        return self.book.plots(board, now)

    def angle(self, wheel, now):
        """The fresh steering angle of a wheel, or None."""
        return self.book.angle(wheel, now)

    # -- why not ---------------------------------------------------------------------------------
    def blocker(self, board):
        """Why a board may not be commanded now, or ""."""
        if not self._client.server_is_ready():
            return "no bench node: start the bench process first"
        return self.book.problem(board)

    def ended(self, board, run):
        """Why the bench node ended or refused this run of a board, "" while it goes."""
        going = self._going.get(board)
        return going.ended if going is not None and going.run is run else ""

    def setpoint_blocker(self):
        """Why setpoints may not be sent now, or ""."""
        if self.count_publishers(SETPOINTS) - (self._setpoints is not None) > 0:
            return "swerve_kinematics sends the setpoints: stop the drive process, keep the loops"
        if self.count_subscribers(SETPOINTS) == 0:
            return "no wheel_controller hears the setpoints: start the loops process"
        return ""

    # -- commands --------------------------------------------------------------------------------
    def send(self, runs, now):
        """runs: {board: Run}, every board that runs now. A board left out stops."""
        for board in list(self._going):
            if board not in runs:
                self._going.pop(board).cancel()
        for board, run in runs.items():
            if board not in self._going or self._going[board].run is not run:
                # new values: the bench node goes over to them without a stop in between
                self._going[board] = BoardRun(self._client, self._names, self.forms[board], run)
            self._going[board].renew(now)

    def stop_all(self):
        """Every run of the bench node, also one that another client asked for."""
        if self._stop_client.service_is_ready():
            self._stop_client.call_async(Trigger.Request())

    def send_setpoints(self, names, position, velocity):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(names)
        msg.position = [float(v) for v in position]
        msg.velocity = [float(v) for v in velocity]
        if self._setpoints is None:
            self._setpoints = self.create_publisher(JointState, SETPOINTS, 10)
        self._setpoints.publish(msg)
