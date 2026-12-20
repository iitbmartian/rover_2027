"""The answers of a board that is ready, for tests that command a board node of rover_can_boards.

A board node sends a command that is not zero only while its board is ready: the board answered its
heartbeat requests right and in time, with the protocol version and configuration hash the node
expects and no `restarted` bit; an ODrive axis is ready while its heartbeat is fresh. A test that
commands a node feeds it these answers on can/<board>/rx, as the CAN driver would.

Example:
    replies = BoardReplies(side, "fr")        # side is a Probe; answers from now on
    wait_for_ready(side, "fr")                # the node says ready on hw/fr/health
    replies.stop()                            # the board falls silent; the node turns not ready
"""

from board_case_nodes import can_frame
from board_node_files import board_parameters
from configs_values import CONFIG, node_id
from rover_msgs.msg import BoardHeartbeat, CanFrame
from rover_test_utils import wait_for

BEAT = 0.1  # s between the heartbeats of an ODrive axis (10 Hz)
STATUS_RESTARTED = 1  # bit 0 of the status byte of an STM32 board: it restarted


def reply_frame(board, total, **values):
    """The CanFrame of a heartbeat reply of `board` that says `total`, the other fields as given,
    0 where not given. The sum wraps in its field, as the board's does."""
    layout = CONFIG.can_class(CONFIG.node(board).class_name)
    reply = layout.frame(layout.heartbeat)
    sum_field = next(f for f in reply.fields if f.name == "sum")
    total %= sum_field.raw_range[1] + 1
    fields = {f.name: 0 for f in reply.fields} | {"sum": total} | values
    return can_frame(node_id(board), reply.type, reply.encode(**fields))


def beat_frame(board, **values):
    """The CanFrame of one heartbeat of an ODrive axis: axis state 8 (closed loop), no error."""
    layout = CONFIG.can_class(CONFIG.node(board).class_name)
    beat = layout.frame(layout.heartbeat)
    fields = {f.name: 0 for f in beat.fields} | {"axis_state": 8} | values
    return can_frame(node_id(board), beat.type, beat.encode(**fields))


class BoardReplies:
    """Answers a board node as its board does, on the rx topic of the board.

    An STM32 board answers each heartbeat request the node sends on can/<board>/tx with the sum of
    its two numbers, the protocol version the node expects and a status of `status`. An ODrive axis
    sends its heartbeat every BEAT seconds, asked or not. `answering` False silences the board:
    the node's verdict turns not ready after its timeout. A value for `config_hash` goes into the
    reply; leave it where the test sets no ready.configuration.equals.

    The heartbeat of an ODrive axis is also a state: count the states of such a board with
    this in mind.

    Example:
        >>> replies = BoardReplies(side, "shoulder")  # doctest: +SKIP
        >>> replies.answering = False  # doctest: +SKIP
    """

    def __init__(self, probe, board, *, status=0, protocol=None, config_hash=0, **reply_values):
        self.board = board
        self.odrive = CONFIG.node(board).class_name == "odrive"
        self.answering = True
        self.status = status
        self.config_hash = config_hash
        self.protocol = (
            board_parameters(board).get("ready.protocol.equals", 0)
            if protocol is None
            else protocol
        )
        self.values = reply_values
        self.requested = None  # the request type of the node, none for an ODrive
        layout = CONFIG.can_class(CONFIG.node(board).class_name)
        if layout.heartbeat_request:
            self.requested = layout.frame(layout.heartbeat_request).type
        self.feed = probe.create_publisher(CanFrame, f"can/{board}/rx", 100)
        self.answered = 0
        if self.odrive:
            self.timer = probe.create_timer(BEAT, self._beat)
        else:
            probe.create_subscription(CanFrame, f"can/{board}/tx", self._on_request, 100)

    def stop(self):
        """The board falls silent."""
        self.answering = False

    def start(self):
        """The board answers again."""
        self.answering = True

    def _on_request(self, frame):
        if not self.answering or frame.type != self.requested:
            return
        total = int(frame.data[0]) + int(frame.data[1])  # numpy uint8 would wrap at 256
        values = {
            "state": self.status,
            "protocol_version": self.protocol,
            "config_hash": self.config_hash,
        } | self.values
        self.feed.publish(reply_frame(self.board, total, **values))
        self.answered += 1

    def _beat(self):
        if self.answering:
            self.feed.publish(beat_frame(self.board, **self.values))
            self.answered += 1


def health_of(probe, board):
    """The newest BoardHeartbeat of the board's node, none before the first."""
    found = probe.messages(f"hw/{board}/health")
    return found[-1] if found else None


def wait_for_ready(probe, board, ready=True, timeout=10.0):
    """Waits until the node's newest health says `ready`, and returns it."""
    wait_for(
        lambda: (health_of(probe, board) or BoardHeartbeat(ready=not ready)).ready == ready,
        timeout,
        f"{board} {'ready' if ready else 'not ready'}",
    )
    return health_of(probe, board)


def wait_for_reason(probe, board, text, timeout=10.0):
    """Waits until the node is not ready for a reason that holds `text`; returns the health."""
    wait_for(
        lambda: (
            health_of(probe, board) is not None
            and not health_of(probe, board).ready
            and text in health_of(probe, board).reason
        ),
        timeout,
        f"{board} not ready with a reason that holds '{text}'",
    )
    return health_of(probe, board)
