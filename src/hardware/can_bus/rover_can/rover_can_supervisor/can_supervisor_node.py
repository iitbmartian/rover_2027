"""can_supervisor: brings the CAN drivers up, keeps watching them and publishes one summary.

Run with `ros2 launch rover_can can.launch.py` (supervisor:=true), or alone:
`ros2 run rover_can can_supervisor --ros-args --params-file <can_topics.yaml> --params-file
<can_supervisor.yaml>` with topics_file and driver_file set.

One node per rover. It configures and activates every driver in the order of
configs/can/buses.yaml and brings a fallen one back when recover is on. It forwards `start`, `stop`
and `restart` to the manager of each bus. It publishes the latched summary can/status as a
DiagnosticArray at status_rate: a status per bus, per board, one for the machine and one overall
with its reason. A late subscriber gets the newest at once, a volatile one within 1/status_rate s.
It sends no frame and never changes a board: a driver's lifecycle and the managers' commands are
all it uses. A stop it forwarded stays a stop. Read-only collectors add the interface, the
controller, the supply, the boards' frames and a flight recorder snapshot
(see docs/can/supervisor.md).
"""

import threading
import time
from dataclasses import replace
from functools import partial
from pathlib import Path

from diagnostic_msgs.msg import DiagnosticArray
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rover_configs import ConfigLoader
from rover_msgs.msg import CanFrame, CanHealth
from rover_msgs.srv import CanControl
from rover_node_kit.node.runner import NodeProcess
from std_srvs.srv import Trigger

from rover_can_supervisor.bus_links import BusLinks
from rover_can_supervisor.bus_watch import BusWatches
from rover_can_supervisor.can_messages import HealthMessage, StatusArray
from rover_can_supervisor.collector_set import CollectorSet
from rover_can_supervisor.collectors.boards import BoardCollector, BoardOptions, BoardPlans
from rover_can_supervisor.collectors.ports import CommandRunner, DiskFiles
from rover_can_supervisor.collectors.recorder import FlightRecorder
from rover_can_supervisor.collectors.snapshot_trigger import SnapshotTrigger
from rover_can_supervisor.control.command_plan import combine
from rover_can_supervisor.control.driver_keeper import KeeperOptions
from rover_can_supervisor.control.supervisor import CanSupervisor, SupervisorTimes
from rover_can_supervisor.node_settings import SettingsReader
from rover_can_supervisor.status.status_text import StatusText

LATCHED = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
)
FRAMES = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)


class CanSupervisorNode(Node):
    """The supervisor of the CAN system: one per rover, started by can.launch.py.

    It never moves hardware, so it has no safe state to command on exit: the drivers and managers
    keep running when it ends, and a driver stays in the lifecycle state it was in.

    Example:
        NodeProcess.run(
            CanSupervisorNode, make_executor=lambda: MultiThreadedExecutor(num_threads=4)
        )
    """

    def __init__(self, **node_kwargs):
        super().__init__("can_supervisor", **node_kwargs)
        self._lock = threading.RLock()  # callbacks run on several threads
        self._settings = SettingsReader.read(self)
        s = self._settings
        config = ConfigLoader().load()
        watches = BusWatches(config, s.topics_file).of(s.buses)
        self._rules = CanSupervisor(
            watches,
            SupervisorTimes(s.manager_timeout, s.state_timeout, s.manager_expected),
            KeeperOptions(s.recover, s.recover_after, s.max_retries, s.confirm_timeout),
            self.get_name(),
            start=self._steady(),
        )
        self._group = ReentrantCallbackGroup()
        self._links = {w.bus: BusLinks(self, w, self._group) for w in watches}
        self._status = self.create_publisher(DiagnosticArray, s.status_topic, LATCHED)
        self._rows = []
        self._health = {}  # bus -> its last HealthReading
        self._snapshot = ("", float("-inf"))  # path, steady time
        self._machine = ({}, None)  # reports by bus, SystemReading
        self._collectors = CollectorSet(
            config, watches, s, s.irq_priority(), CommandRunner(), DiskFiles()
        )
        self._boards = self._board_collector(config, s) if s.board_details else None
        self._recorder = self._flight_recorder(config, s) if s.recorder else None
        self._trigger = SnapshotTrigger(self.get_name(), s.snapshot_holdoff)
        self._subscribe(watches, s)
        self.create_service(
            CanControl, s.control_service, self._on_control, callback_group=self._group
        )
        self.create_service(
            Trigger, s.snapshot_service, self._on_snapshot, callback_group=self._group
        )
        self.create_timer(s.period, self._cycle, callback_group=self._group)
        # its own timer and group: it keeps its rate beside the lifecycle poll and frame bursts
        self.create_timer(
            1.0 / s.status_rate, self._publish, callback_group=MutuallyExclusiveCallbackGroup()
        )
        self.create_timer(
            s.collect_period, self._collect, callback_group=MutuallyExclusiveCallbackGroup()
        )
        self.get_logger().info(f"supervising {', '.join(self._links)}")

    def _steady(self):
        return time.monotonic()

    def _ros_seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _board_collector(self, config, s):
        hashes = self._launch_hashes()
        options = BoardOptions(s.rate_window, s.rate_fraction, s.latency_warn, s.restart_window)
        return BoardCollector(BoardPlans.of(config, hashes), options)

    @staticmethod
    def _launch_hashes():
        """config_hash of each wheel board, as the launch gives it to wheel_sensor; {} without."""
        try:
            from rover_configs.wheel_boards.parameter_composer import ParameterComposer

            return ParameterComposer.installed().for_node("wheel_sensor")["config_hash"]
        except (ImportError, ValueError, OSError, KeyError):
            return {}

    def _flight_recorder(self, config, s):
        folder = Path(s.log_dir).expanduser()
        names = [n.name for n in config.nodes]
        return FlightRecorder(names, s.snapshot_frames, s.snapshot_window, folder, s.snapshot_files)

    def _subscribe(self, watches, s):
        for watch in watches:
            self.create_subscription(
                CanHealth,
                watch.health_topic,
                partial(self._on_health, watch.bus),
                LATCHED,
                callback_group=self._group,
            )
        if not (self._boards or self._recorder):
            return
        for topic, board, way in self._frame_topics(watches, s):
            self.create_subscription(
                CanFrame,
                topic,
                partial(self._on_frame, board, way),
                FRAMES,
                callback_group=self._group,
            )

    @staticmethod
    def _frame_topics(watches, s):
        """(topic, board, rx or tx) of every board's frame topics, from the names file patterns."""
        patterns = (("rx", s.rx_topic), ("tx", s.tx_topic))
        return [
            (pattern.format(device=board), board, way)
            for watch in watches
            for board in watch.boards
            for way, pattern in patterns
        ]

    def _on_health(self, bus, message):
        reading = HealthMessage.reading(message, self._ros_seconds())
        now = self._steady()
        with self._lock:
            if self._boards:
                reading = self._with_restarts(reading, now)
            self._health[bus] = reading
            self._rules.take_health(bus, reading, now)

    def _with_restarts(self, reading, now):
        boards = tuple(
            replace(b, restarts_recent=self._boards.restarts_recent(b.name, now))
            for b in reading.boards
        )
        return replace(reading, boards=boards)

    def _on_frame(self, board, way, message):
        data = bytes(message.data)[: message.length]
        now = self._steady()
        with self._lock:
            if self._boards:
                self._boards.take(board, way, message.type, data, now)
            if self._recorder:
                self._recorder.take(board, way, now, message.type, data)

    def _on_state(self, bus, label):
        with self._lock:
            self._rules.take_driver_state(bus, label, self._steady())

    def _on_step(self, bus, step, success):
        with self._lock:
            self._rules.step_done(bus, step, success, self._steady())
        say = self.get_logger().info if success else self.get_logger().warn
        say(f"{bus}: {step} {'done' if success else 'failed'}")

    def _cycle(self):
        for bus, links in self._links.items():
            links.expire()
            links.ask_state(partial(self._on_state, bus))
        with self._lock:
            steps = self._rules.steps(self._steady())
        for bus, step in steps:
            self._links[bus].change_state(step, partial(self._on_step, bus, step))

    def _collect(self):
        now = self._steady()
        with self._lock:
            silent = {bus: self._silent(health) for bus, health in self._health.items()}
        reports, system = self._collectors.collect(now, silent)
        with self._lock:
            self._machine = (reports, system)

    @staticmethod
    def _silent(health):
        return any(b.state in ("lost", "unhealthy") for b in health.boards)

    def _publish(self):
        now = self._steady()
        with self._lock:
            reports, system = self._machine
            rows = self._rules.rows(now, reports, self._details(now), system, self._noticed(now))
            self._rows = rows
            reason = self._trigger.check(rows, now) if self._recorder else None
            if reason:
                self._take_snapshot(reason, rows, now)
        self._status.publish(StatusArray.of(rows, self.get_clock().now().to_msg()))

    def _details(self, now):
        if not self._boards:
            return {}
        found = {}
        for health in self._health.values():
            for board in health.boards:
                found[board.name] = self._boards.detail(
                    board.name, board.state, board.heartbeat_delay, now
                )
        return found

    def _noticed(self, now):
        path, taken = self._snapshot
        return path if now - taken <= self._settings.snapshot_notice else ""

    def _take_snapshot(self, reason, rows, now):
        report = StatusText.report(rows, self.get_name())
        stamp = time.strftime("%Y-%m-%d_%H-%M-%S")
        path = self._recorder.snapshot(reason, stamp, now, report)
        self._snapshot = (str(path), now)
        self.get_logger().warn(f"snapshot of the last frames: {path}")
        return path

    def _on_snapshot(self, request, response):
        with self._lock:
            if not self._recorder:
                response.success, response.message = False, "the recorder is off (recorder: false)"
                return response
            path = self._take_snapshot("requested", self._rows, self._steady())
        response.success, response.message = True, str(path)
        return response

    def _on_control(self, request, response):
        with self._lock:
            plan = self._rules.plan(request.action, list(request.boards), request.bus)
            rows = list(self._rows)
        if plan.error:
            response.success, response.message = False, plan.error
            return response
        if plan.action == "status":
            lines = StatusText.lines(rows, self.get_name(), set(request.boards), request.bus)
            response.success, response.message = True, "\n".join(lines)
            return response
        with self._lock:
            self._rules.begin(plan)
        results = []
        for forward in plan.forwards:
            ok, text = self._links[forward.bus].control(
                plan.action, forward.boards, self._settings.command_timeout
            )
            results.append((forward.bus, ok, text))
        with self._lock:
            self._rules.finish(plan, {bus: ok for bus, ok, _ in results})
        response.success, response.message = combine(results)
        return response


def main():
    """Entry point of `ros2 run rover_can can_supervisor`."""
    NodeProcess.run(CanSupervisorNode, make_executor=lambda: MultiThreadedExecutor(num_threads=4))
