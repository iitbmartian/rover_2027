"""A board node sends a command that is not zero only while its board is ready. A board that does
not answer, that answers with another configuration hash or that has fallen silent gets the safe
frame and no command, and the dump and the health name the reason. A zero command always passes.
An ODrive axis is ready while its heartbeat is fresh. A fake CAN driver feeds the topics and a fake
board answers the heartbeat (board_replies)."""

import pytest
from board_node_files import board_argv
from board_replies import BoardReplies, wait_for_ready, wait_for_reason
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rover_msgs.msg import (
    BoardHeartbeat,
    CanFrame,
    OdriveBoardCommand,
    Stm32BoardCommand,
)
from rover_test_utils import NodeProcess, Probe, settle, wait_for
from std_srvs.srv import Trigger

pytestmark = pytest.mark.ros

LATCHED = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
)
QUIET = 0.3  # s a node gets to send what it should not
STOP = bytes(5)  # the safe frame of an STM32 board: duty 0, sequence 0
HASH = 4660  # a configuration hash the tests give the node to expect
OTHER_HASH = 4661
NO_REPLY = "the board is not ready: no heartbeat reply yet"
OTHER_CONFIGURATION = "the board is not ready: flashed with another configuration"


class Side(Probe):
    """The CAN driver's side of one board node and the user of its command topic."""

    def __init__(self, board):
        super().__init__(f"{board}_not_ready")
        self.board = board
        self.odrive = board in ("shoulder", "elbow")
        kind = OdriveBoardCommand if self.odrive else Stm32BoardCommand
        self.command = self.create_publisher(kind, f"hw/{board}/command", 10)
        self.listen(f"hw/{board}/health", BoardHeartbeat, LATCHED)
        self.listen(f"can/{board}/tx", CanFrame, 1000)

    def up(self):
        """The node is there and hears the commands."""
        return bool(self.messages(f"hw/{self.board}/health")) and (
            self.command.get_subscription_count() > 0
        )

    def frames(self, kind):
        """The bytes of the frames of this type the node sent, in order."""
        return [
            bytes(f.data[: f.length])
            for f in self.messages(f"can/{self.board}/tx")
            if f.type == kind
        ]

    def dump_value(self, key):
        """The text after `key` on its line of the dump."""
        answer = self.call(Trigger, f"{self.board}_board/dump", Trigger.Request())
        assert answer.success
        for line in answer.message.splitlines():
            if line.startswith(f"  {key} "):
                return line[len(key) + 3 :]
        raise AssertionError(f"no line {key} in the dump")


def duty(first, second):
    message = Stm32BoardCommand()
    message.motor1.duty = first
    message.motor2.duty = second
    return message


def velocity(value=float("nan"), state=-1):
    message = OdriveBoardCommand()
    message.requested_state = state
    message.control_mode = message.input_mode = -1
    message.input_velocity = value
    message.input_position = float("nan")
    return message


def moving(frames):
    """The frames that carry a command: not the safe frame."""
    return [f for f in frames if f != STOP]


def started(board, tmp_path, **more):
    side = Side(board)
    node = NodeProcess(board_argv(board, tmp_path, accept_commands=True, **more))
    return side, node


@pytest.mark.parametrize("board", ("fr", "wrist"))
@pytest.mark.limit(60)
def test_a_board_that_does_not_answer_gets_the_safe_frame_and_no_duty(ros, tmp_path, board):
    side, node = started(board, tmp_path)
    with ros.running(side), node:
        wait_for(side.up, 10.0, "the node")
        assert not side.messages(f"hw/{board}/health")[-1].ready
        side.command.publish(duty(0.5, 0.5))
        wait_for(lambda: side.frames(9), 5.0, "the safe frame")
        settle(QUIET)
        assert side.frames(9) and moving(side.frames(9)) == []  # the stop only, no duty
        assert NO_REPLY in side.dump_value("tx")
        assert side.dump_value("commands_sent") == "0"
        assert int(side.dump_value("commands_refused")) >= 1
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_a_board_with_another_configuration_hash_is_refused_until_the_hash_is_right(ros, tmp_path):
    board = "fr"
    side, node = started(board, tmp_path, **{"ready.configuration.equals": HASH})
    replies = BoardReplies(side, board, config_hash=OTHER_HASH)
    with ros.running(side), node:
        wait_for(side.up, 10.0, "the node")
        health = wait_for_reason(side, board, "flashed with another configuration")
        assert health.config_hash == OTHER_HASH
        side.command.publish(duty(0.5, 0.5))
        wait_for(lambda: side.frames(9), 5.0, "the safe frame")
        settle(QUIET)
        assert moving(side.frames(9)) == []
        assert OTHER_CONFIGURATION in side.dump_value("tx")

        replies.config_hash = HASH  # the board is flashed with the configuration of the node
        wait_for_ready(side, board)
        side.command.publish(duty(0.5, 0.5))
        wait_for(lambda: moving(side.frames(9)), 5.0, "the duty")
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_commands_pass_while_the_board_answers_and_stop_when_the_answers_stop(ros, tmp_path):
    board = "fr"
    side, node = started(board, tmp_path)
    replies = BoardReplies(side, board)
    with ros.running(side), node:
        wait_for(side.up, 10.0, "the node")
        wait_for_ready(side, board)
        side.command.publish(duty(0.5, 0.5))
        wait_for(lambda: moving(side.frames(9)), 5.0, "the duty")
        assert side.dump_value("commands_sent") == "1"

        replies.stop()
        wait_for_reason(side, board, "no heartbeat for more than")
        sent = len(side.frames(9))
        side.command.publish(duty(0.5, 0.5))
        wait_for(lambda: len(side.frames(9)) > sent, 5.0, "the safe frame")
        settle(QUIET)
        assert moving(side.frames(9)[sent:]) == []  # no duty after the answers stopped
        assert side.dump_value("commands_sent") == "1"
        assert "no heartbeat for more than" in side.dump_value("tx")

        replies.start()
        wait_for_ready(side, board)
        side.command.publish(duty(0.5, 0.5))
        wait_for(lambda: side.dump_value("commands_sent") == "2", 5.0, "the command again")
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_a_zero_command_passes_to_a_board_that_is_not_ready(ros, tmp_path):
    board = "fr"
    side, node = started(board, tmp_path)
    with ros.running(side), node:
        wait_for(side.up, 10.0, "the node")
        side.command.publish(duty(0.0, 0.0))
        wait_for(lambda: side.dump_value("commands_sent") == "1", 5.0, "the zero command")
        assert side.frames(9) == [STOP]  # a zero command is the safe frame
        assert side.dump_value("commands_refused") == "0"
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_an_axis_without_a_heartbeat_gets_no_velocity_and_no_state(ros, tmp_path):
    board = "shoulder"
    side, node = started(board, tmp_path)
    with ros.running(side), node:
        wait_for(side.up, 10.0, "the node")
        assert not side.messages(f"hw/{board}/health")[-1].ready
        # the topic keeps only the newest command: the second goes after the first is refused
        side.command.publish(velocity(5.0))
        wait_for(lambda: int(side.dump_value("commands_refused")) >= 1, 5.0, "the velocity refused")
        side.command.publish(velocity(state=8))  # a state alone is not a zero command either
        wait_for(lambda: int(side.dump_value("commands_refused")) >= 2, 5.0, "the state refused")
        settle(QUIET)
        assert side.frames(13) == [] and side.frames(7) == []  # nothing was sent before: no stop
        assert NO_REPLY in side.dump_value("tx")
        assert side.dump_value("commands_sent") == "0"
        assert node.alive(), node.output()


@pytest.mark.limit(60)
def test_an_axis_takes_commands_while_its_heartbeat_is_fresh_and_not_after(ros, tmp_path):
    board = "shoulder"
    side, node = started(board, tmp_path)
    replies = BoardReplies(side, board)
    with ros.running(side), node:
        wait_for(side.up, 10.0, "the node")
        wait_for_ready(side, board)
        side.command.publish(velocity(5.0))
        wait_for(lambda: len(side.frames(13)) == 1, 5.0, "the velocity")
        assert side.frames(13)[0] != bytes(8)

        replies.stop()  # the heartbeat stops: the axis is not ready after 0.5 s
        wait_for_reason(side, board, "no heartbeat for more than")
        side.command.publish(velocity(5.0))
        wait_for(lambda: len(side.frames(13)) == 2, 5.0, "the stop of the velocity")
        side.command.publish(velocity(state=8))
        wait_for(lambda: len(side.frames(13)) == 3, 5.0, "the stop for the state")
        settle(QUIET)
        assert side.frames(13)[1:] == [bytes(8)] * 2  # a zero velocity for each refusal, no more
        assert side.frames(7) == []  # the state was not sent
        assert side.dump_value("commands_sent") == "1"

        side.command.publish(velocity(0.0))  # a zero velocity passes
        wait_for(lambda: side.dump_value("commands_sent") == "2", 5.0, "the zero velocity")

        replies.start()
        wait_for_ready(side, board)
        side.command.publish(velocity(state=8))
        wait_for(lambda: len(side.frames(7)) == 1, 5.0, "the state")
        assert node.alive(), node.output()
