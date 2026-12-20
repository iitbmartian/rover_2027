"""box_supervisor: makes one biobox the active one, and operates its LED and Peltier.

SelectBox goals switch the box (BoxSwitch), dashboard requests become relay_commands (RelayKeeper).
Both are moved on by one timer on wall time. Values: configs/bio/nodes/box_supervisor.yaml, the box
addresses and command_timeout: configs/bio/biobox.yaml, names: configs/bio/names.yaml.
"""

import threading
import time

from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from rclpy.task import Future
from rover_configs import BoardFile
from rover_msgs.action import SelectBox
from rover_msgs.msg import BioboxOutputs
from rover_msgs.srv import ConnectBox
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.node.runner import NodeProcess
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Bool, UInt8

from rover_bio_control.box_supervisor.box_addresses import BoxAddresses
from rover_bio_control.box_supervisor.box_switch import BoxSwitch, SwitchAction, SwitchTimeouts
from rover_bio_control.box_supervisor.relay_keeper import RelayKeeper
from rover_bio_control.settings import PackageFiles

NAME = "box_supervisor"
TIMES = ["connect_timeout", "first_frame_timeout", "confirm_timeout", "max_on_time", "tick_rate"]
DEPTHS = ["qos.feed_depth", "qos.command_depth", "qos.request_depth", "qos.board_state_depth"]


class BoxSupervisorNode(Node):
    """Serves select_box, calls connect_box, sends relay_commands and publishes the outputs.

    Example:
        ros2 run rover_bio_control box_supervisor \
            --ros-args --params-file configs/bio/nodes/box_supervisor.yaml
    """

    def __init__(self, **node_kwargs):
        super().__init__(NAME, **node_kwargs)
        read = RequiredSettings(self, PackageFiles.source(NAME)).read
        values = {name: float(read(name)) for name in TIMES}
        depths = {name.removeprefix("qos."): int(read(name)) for name in DEPTHS}
        board = BoardFile.load(read("board_file") or None)
        numbers = [*TIMES, *DEPTHS]
        NodeParameters.guard(self, numbers, positive=tuple(numbers), fixed=(*numbers, "board_file"))
        self._confirm_timeout = values["confirm_timeout"]
        self._addresses = BoxAddresses.from_board(board.values)
        self._keeper = RelayKeeper(
            float(board.require("command_timeout")) / 4,
            values["max_on_time"],
            values["confirm_timeout"],
        )
        self._switch = BoxSwitch(
            SwitchTimeouts(
                confirm=values["confirm_timeout"],
                connect=values["connect_timeout"],
                first_frame=values["first_frame_timeout"],
            )
        )
        self._lock = threading.Lock()
        self._goal_open = False
        self._assay_running = False
        self._done = None
        self._goal = None
        self._warned = False
        self._last_state = None
        self._fed_stage = None
        self._make_interfaces(values["tick_rate"], depths)
        self._publish_active_box()

    def _make_interfaces(self, tick_rate, depths):
        """depths: queue depth of each topic, by the key under qos. in the file."""
        group = ReentrantCallbackGroup()
        self._active_pub = self.create_publisher(UInt8, "active_box", LATCHED)
        self._command_pub = self.create_publisher(
            BioboxOutputs, "relay_commands", depths["command_depth"]
        )
        self._state_pub = self.create_publisher(BioboxOutputs, "output_state", LATCHED)
        self._connect = self.create_client(ConnectBox, "connect_box", callback_group=group)
        sub = self.create_subscription
        feed_qos = QoSProfile(
            depth=depths["feed_depth"], reliability=QoSReliabilityPolicy.BEST_EFFORT
        )
        sub(CompressedImage, "feed", self._on_feed, feed_qos, callback_group=group)
        self._assay_sub = sub(
            Bool, "assay_running", self._on_assay_running, LATCHED, callback_group=group
        )
        request_depth, state_depth = depths["request_depth"], depths["board_state_depth"]
        sub(BioboxOutputs, "output_request", self._on_request, request_depth, callback_group=group)
        sub(BioboxOutputs, "board_state", self._on_board_state, state_depth, callback_group=group)
        self._select_server = ActionServer(
            self,
            SelectBox,
            "select_box",
            execute_callback=self._execute,
            callback_group=group,
        )
        wall = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1.0 / tick_rate, self._tick, callback_group=group, clock=wall)

    def destroy_node(self):
        """Destroy the select_box server too: Node.destroy_node leaves action servers alive."""
        self._select_server.destroy()
        super().destroy_node()

    def _on_feed(self, _frame):
        now = time.monotonic()
        with self._lock:
            self._switch.on_frame(now, now)

    def _on_assay_running(self, message):
        self._assay_running = bool(message.data)

    def _on_request(self, message):
        """A dashboard request; ignored during a box switch, so only the off reaches the old box."""
        with self._lock:
            if self._switch.busy:
                why = f"request for box {message.box} ignored: a box switch is running"
            else:
                now = time.monotonic()
                why = self._keeper.request(message.box, message.led, message.peltier, now)
        if why:
            self.get_logger().info(why)

    def _on_board_state(self, message):
        now = time.monotonic()
        with self._lock:
            self._keeper.on_state(message.box, message.led, message.peltier, now)
            self._switch.on_state(message.box, message.led, message.peltier, now)

    def _refusal(self):
        """Why a new goal cannot start now, or None. Claims the switch when it can."""
        with self._lock:
            if self._assay_runs():
                return "assay run in progress"
            if self._goal_open:
                return "a box switch is running"
            self._goal_open = True
        return None

    def _assay_runs(self):
        """The last assay_running, as long as its publisher is still there: a stopped
        assay_supervisor leaves its latched True behind."""
        return self._assay_running and self.count_publishers(self._assay_sub.topic_name) > 0

    async def _execute(self, goal):
        """Run one switch to the end, then answer the goal. A refused goal is aborted at once
        with the reason, and leaves a running switch alone."""
        why = self._refusal()
        if why:
            return self._answer(goal, False, why)
        box = goal.request.box
        try:
            self._addresses.address(box)
        except ValueError as error:
            return self._finish_goal(goal, False, str(error))
        with self._lock:
            self._goal, self._done = goal, Future()
            self._switch.start(box, time.monotonic())
            done = self._done
        self._publish_active_box()
        await done
        result = self._switch.result
        return self._finish_goal(goal, result.success, result.message)

    def _finish_goal(self, goal, success, message):
        with self._lock:
            self._goal_open, self._goal = False, None
        return self._answer(goal, success, message)

    def _answer(self, goal, success, message):
        """The result, with the box active now and its address ("" when none)."""
        if success:
            goal.succeed()
        else:
            goal.abort()
            self.get_logger().warn(f"select_box failed: {message}")
        active = self._switch.active_box
        address = self._addresses.address(active) if active else ""
        return SelectBox.Result(
            success=success, message=message, active_box=active, address=address
        )

    def _tick(self):
        """Move the switch on, send a due command and publish the outputs when they change."""
        now = time.monotonic()
        with self._lock:
            action = self._switch.tick(now)
            self._act(action, now)
            command = self._keeper.tick(now)
        self._send_feedback()
        if command:
            self._command_pub.publish(
                BioboxOutputs(box=command.box, led=command.led, peltier=command.peltier)
            )
        self._publish_output_state(now)

    def _send_feedback(self):
        stage = self._switch.stage
        if self._goal is not None and stage != self._fed_stage and self._switch.busy:
            self._goal.publish_feedback(SelectBox.Feedback(stage=stage))
        self._fed_stage = stage

    def _act(self, action, now):
        if action == SwitchAction.SWITCH_OFF:
            self._keeper.all_off(now)
        elif action == SwitchAction.CONNECT:
            if not self._switch.reconnect:
                self._keeper.set_box(0, now)
            self._call_connect(now)
        elif action == SwitchAction.DONE:
            if not (self._switch.reconnect and self._switch.result.success):
                self._keeper.set_box(self._switch.active_box, now)
            self._publish_active_box()
            if self._done is not None:
                self._done.set_result(True)

    def _call_connect(self, now):
        box = self._switch.target
        if not self._connect.service_is_ready():
            self._switch.on_connect_reply(False, "biobox_driver is not running", now)
            return
        request = ConnectBox.Request(box=box, address=self._addresses.address(box))
        self._connect.call_async(request).add_done_callback(self._on_connect_reply)

    def _on_connect_reply(self, future):
        reply = future.result()
        with self._lock:
            self._switch.on_connect_reply(reply.success, reply.message, time.monotonic())

    def _publish_active_box(self):
        self._active_pub.publish(UInt8(data=self._switch.active_box))

    def _publish_output_state(self, now):
        keeper = self._keeper
        board = keeper.board
        state = (keeper.box, bool(board and board.led), bool(board and board.peltier))
        state += (keeper.confirmed,)
        self._warn_unconfirmed(now)
        if state == self._last_state:
            return
        self._last_state = state
        box, led, peltier, confirmed = state
        message = BioboxOutputs(box=box, led=led, peltier=peltier, confirmed=confirmed)
        message.header.stamp = self.get_clock().now().to_msg()
        self._state_pub.publish(message)

    def _warn_unconfirmed(self, now):
        late = self._keeper.unconfirmed_for(now) > self._confirm_timeout and self._keeper.box
        if late and not self._warned:
            wanted = self._keeper.wanted
            self.get_logger().warn(
                f"box {self._keeper.box}: led {wanted.led}, peltier {wanted.peltier} not "
                f"confirmed by the board within {self._confirm_timeout} s"
            )
        self._warned = bool(late)


def main():
    NodeProcess.run(BoxSupervisorNode, make_executor=MultiThreadedExecutor)


if __name__ == "__main__":
    main()
