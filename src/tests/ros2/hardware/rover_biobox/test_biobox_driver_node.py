"""biobox_driver against fake boards: TCP servers on 127.0.0.1 that send frames and states."""

import socket
import struct
import threading
import time

import pytest
import yaml
from rclpy.clock import Clock
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from rover_biobox.biobox_driver.biobox_driver_node import BioboxDriverNode
from rover_biobox.biobox_driver.feed_layout import FeedLayout
from rover_biobox.biobox_driver.feed_link import FeedLink, SocketValues
from rover_biobox.settings import PackageFiles
from rover_configs import BoardFile
from rover_msgs.msg import BioboxOutputs
from rover_msgs.srv import ConnectBox
from rover_test_utils import Probe, settle, wait_for
from sensor_msgs.msg import CompressedImage

pytestmark = pytest.mark.ros

HOST = "127.0.0.1"
FEED_QOS = QoSProfile(depth=5, reliability=QoSReliabilityPolicy.BEST_EFFORT)


class FakeServer:
    """One port of the board: accepts one client at a time, records what it sends."""

    def __init__(self, port=0, on_data=None):
        self._on_data = on_data or (lambda data: None)
        self._server = socket.create_server((HOST, port))
        self._server.settimeout(0.05)
        self.port = self._server.getsockname()[1]
        self.client = None
        self.accepted = 0
        self.received = bytearray()
        self._done = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        while not self._done.is_set():
            try:
                client, _ = self._server.accept()
            except (TimeoutError, OSError):
                self._read()
                continue
            client.settimeout(0.05)
            self.client, self.accepted = client, self.accepted + 1

    def _read(self):
        client = self.client
        if client is None:
            return
        try:
            data = client.recv(4096)
        except (TimeoutError, OSError):
            return
        if data:
            self.received += data
            self._on_data(data)

    def send(self, data):
        wait_for(lambda: self.client, 5, "a client")
        self.client.sendall(data)

    def drop(self):
        client, self.client = self.client, None
        if client:
            client.close()

    def connected(self):
        """True while the client's socket is open from its side."""
        client = self.client
        if client is None:
            return False
        try:
            return client.recv(1, socket.MSG_PEEK | socket.MSG_DONTWAIT) != b""
        except BlockingIOError:
            return True
        except OSError:
            return False

    def close(self):
        self._done.set()
        self._thread.join()
        self.drop()
        self._server.close()


def packets(data):
    """(type, data) of each whole [type, length, data] packet."""
    cut, rest = [], bytes(data)
    while len(rest) >= 2 and len(rest) >= 2 + rest[1]:
        cut.append((rest[0], rest[2 : 2 + rest[1]]))
        rest = rest[2 + rest[1] :]
    return cut


class FakeBox:
    """A biobox: its feed and control ports, on the ports of the test's board file.

    Like biobox_logic.cpp, the control port sends a state only for a state_request (its token) and
    when an output changes (token 0): a command that changes nothing gets no answer of its own.
    """

    def __init__(self, feed_port=0, control_port=0):
        self.outputs = (0, 0)  # led, peltier
        self._pending = bytearray()
        self.feed = FakeServer(feed_port)
        self.control = FakeServer(control_port, self._answer)

    def _answer(self, data):
        self._pending += data
        done = packets(self._pending)
        del self._pending[: sum(2 + len(body) for _, body in done)]
        for kind, body in done:
            if kind == 2:
                self.state(body[0], *self.outputs)
            elif kind == 1 and tuple(body) != self.outputs:
                self.outputs = tuple(body)
                self.state(0, *self.outputs)

    def relay_commands(self):
        return [tuple(body) for kind, body in packets(self.control.received) if kind == 1]

    def frame(self, sequence, jpeg=b"\xff\xd8jpeg\xff\xd9", capture_ms=1000, kind=16):
        self.feed.send(struct.pack("<BIII", kind, capture_ms, sequence, len(jpeg)) + jpeg)

    def state(self, token, led, peltier):
        self.control.send(bytes([3, 3, token, led, peltier]))

    def close(self):
        self.feed.close()
        self.control.close()


def free_port():
    with socket.socket() as sock:
        sock.bind((HOST, 0))
        return sock.getsockname()[1]


@pytest.fixture
def box(tmp_path):
    """Box 1 and the board file with its ports. Box 2 is made on the same ports by `second`."""
    first = FakeBox()
    values = yaml.safe_load(open(BoardFile.load().path, encoding="utf-8"))
    values["biobox"]["ros__parameters"]["feed_port"] = first.feed.port
    values["biobox"]["ros__parameters"]["control_port"] = first.control.port
    path = tmp_path / "biobox.yaml"
    path.write_text(yaml.safe_dump(values), encoding="utf-8")
    first.path = str(path)
    yield first
    first.close()


def build(board_file, **params):
    values = {"board_file": board_file, "retry_delay": 0.2, "connect_timeout": 1.0, **params}
    overrides = [Parameter(k, value=v) for k, v in values.items()]
    name = "biobox_driver"
    return BioboxDriverNode(cli_args=PackageFiles().cli_args(name), parameter_overrides=overrides)


def probe():
    made = Probe("driver_probe")
    made.listen("feed", CompressedImage, FEED_QOS)
    made.listen("biobox/board_state", BioboxOutputs)
    made.commands = made.create_publisher(BioboxOutputs, "relay_commands", 10)
    return made


def connect(probe, box, address=HOST, timeout=5.0):
    request = ConnectBox.Request(box=box, address=address)
    return probe.call(ConnectBox, "biobox/connect_box", request, timeout)


def test_it_connects_to_no_box_at_start(ros, box):
    with ros.running(build(box.path), probe()):
        settle(0.5)
        assert (box.feed.accepted, box.control.accepted) == (0, 0)


def test_a_frame_is_published_with_its_board_stamp(ros, box):
    listener = probe()
    with ros.running(build(box.path), listener):
        answer = connect(listener, 1)
        assert answer.success, answer.message
        before = time.time()
        box.frame(0, jpeg=b"first")
        listener.wait_for_messages("feed", 1)
        settle(0.4)  # the second frame arrives late: the offset of the first is kept
        box.frame(1, jpeg=b"second", capture_ms=1200)
        frames = listener.wait_for_messages("feed", 2)
        assert [bytes(f.data) for f in frames] == [b"first", b"second"]
        assert {f.format for f in frames} == {"jpeg"}
        assert {f.header.frame_id for f in frames} == {"biobox_camera"}
        first, second = (f.header.stamp.sec + f.header.stamp.nanosec * 1e-9 for f in frames)
        assert first == pytest.approx(before, abs=1.0)
        assert second - first == pytest.approx(0.2, abs=0.01)


def test_a_board_that_is_down_fails_the_connect(ros, box):
    listener = probe()
    port = free_port()
    with ros.running(build(box.path), listener):
        box.feed.close()
        box.feed = FakeServer(port)  # the feed elsewhere: the board file's feed port is closed
        answer = connect(listener, 1)
        assert not answer.success
        assert "feed" in answer.message


def test_a_board_that_does_not_answer_times_out(ros, box):
    listener = probe()
    with ros.running(build(box.path, connect_timeout=0.5), listener):
        start = time.monotonic()
        answer = connect(listener, 1, address="10.255.255.1")  # nothing answers there
        assert not answer.success
        assert time.monotonic() - start < 3.0


def test_success_needs_both_sockets(ros, box):
    listener = probe()
    with ros.running(build(box.path), listener):
        box.control.close()
        answer = connect(listener, 1)
        assert not answer.success
        assert "control" in answer.message
        wait_for(lambda: not box.feed.connected(), 5, "the feed socket to be closed again")


def test_after_a_drop_it_reconnects_to_the_same_box(ros, box):
    listener = probe()
    with ros.running(build(box.path), listener):
        assert connect(listener, 1).success
        box.frame(0)
        listener.wait_for_messages("feed", 1)
        box.feed.drop()
        wait_for(lambda: box.feed.accepted == 2, 5, "the driver to connect again")
        box.frame(1)
        listener.wait_for_messages("feed", 2)


def test_a_silent_feed_is_dropped_and_connected_again(ros, box):
    listener = probe()
    with ros.running(build(box.path, read_timeout=0.5), listener):
        assert connect(listener, 1).success
        wait_for(lambda: box.feed.accepted == 2, 3, "a new feed connection after the silence")


@pytest.mark.parametrize("name", ["poll_period", "read_bytes", "qos.feed_depth"])
def test_a_value_of_zero_stops_the_start(box, name):
    with pytest.raises(ValueError, match=name):
        build(box.path, **{name: 0 if name != "poll_period" else 0.0})


def test_a_frame_out_of_step_reconnects(ros, box):
    listener = probe()
    with ros.running(build(box.path), listener):
        assert connect(listener, 1).success
        box.frame(0, kind=3)
        wait_for(lambda: box.feed.accepted == 2, 5, "the driver to connect again")
        box.frame(1)
        listener.wait_for_messages("feed", 1)


def test_a_switch_closes_the_old_box_and_never_publishes_its_frames(ros, box):
    listener = probe()
    with ros.running(build(box.path), listener):
        assert connect(listener, 1).success
        box.frame(0, jpeg=b"old")
        listener.wait_for_messages("feed", 1)
        old_feed = box.feed.client
        # the second box answers on the same ports, as each box does on its own address
        assert connect(listener, 2).success
        wait_for(lambda: box.feed.accepted == 2, 5, "the new connection")
        try:
            old_feed.sendall(struct.pack("<BIII", 16, 0, 1, 3) + b"old")
        except OSError:
            pass  # already closed by the driver, as it should be
        box.frame(0, jpeg=b"new")
        settle(0.5)
        assert [bytes(f.data) for f in listener.messages("feed")] == [b"old", b"new"]


def test_a_relay_command_reaches_the_board_as_its_packet(ros, box):
    listener = probe()
    with ros.running(build(box.path), listener):
        assert connect(listener, 1).success
        listener.commands.publish(BioboxOutputs(box=1, led=True, peltier=False))
        wait_for(lambda: box.relay_commands() == [(1, 0)], 5, "the packet")


def test_a_command_for_another_box_is_ignored(ros, box):
    listener = probe()
    with ros.running(build(box.path), listener):
        assert connect(listener, 1).success
        listener.commands.publish(BioboxOutputs(box=2, led=True, peltier=True))
        settle(0.5)
        listener.commands.publish(BioboxOutputs(box=1, led=False, peltier=True))
        wait_for(lambda: box.relay_commands(), 5, "the packet for box 1")
        assert box.relay_commands() == [(0, 1)]


def test_a_state_packet_is_published_as_the_board_state(ros, box):
    listener = probe()
    with ros.running(build(box.path), listener):
        assert connect(listener, 3).success
        box.state(0, 1, 0)
        state = listener.wait_for_messages("biobox/board_state", 1)[-1]
        assert (state.box, state.led, state.peltier, state.confirmed) == (3, True, False, True)


def test_a_connect_asks_the_board_for_its_state(ros, box):
    listener = probe()
    with ros.running(build(box.path), listener):
        assert connect(listener, 1).success
        state = listener.wait_for_messages("biobox/board_state", 1)[-1]
        assert (state.box, state.led, state.peltier, state.confirmed) == (1, False, False, True)


def test_a_command_that_changes_nothing_still_gets_a_board_state(ros, box):
    listener = probe()
    with ros.running(build(box.path), listener):
        assert connect(listener, 1).success
        listener.wait_for_messages("biobox/board_state", 1)
        listener.commands.publish(BioboxOutputs(box=1, led=False, peltier=False))
        listener.wait_for_messages("biobox/board_state", 2)


def test_each_request_has_its_own_token_and_never_0(ros, box):
    listener = probe()
    with ros.running(build(box.path), listener):
        assert connect(listener, 1).success
        for _ in range(3):
            listener.commands.publish(BioboxOutputs(box=1, led=True, peltier=False))
        wait_for(lambda: len(requests(box)) == 4, 5, "four state requests")
        assert requests(box) == [1, 2, 3, 4]


def requests(box):
    return [body[0] for kind, body in packets(box.control.received) if kind == 2]


def test_a_frame_of_a_replaced_box_is_not_published(ros, box):
    """A frame the old link was delivering while the switch ran comes with the old generation."""
    node, listener = build(box.path), probe()
    with ros.running(node, listener):
        assert connect(listener, 1).success
        old = node._generation
        assert connect(listener, 2).success
        header = FeedLayout.from_board(BoardFile.load(box.path).values)
        frame = header.parse_header(struct.pack("<BIII", 16, 0, 0, 3))
        node._on_frame(old, frame, b"old", time.time())
        settle(0.3)
        assert listener.count("feed") == 0


def test_lost_frames_are_counted_from_sequence_gaps(box):
    layout = FeedLayout.from_board(BoardFile.load(box.path).values)
    frames = []
    link = FeedLink(
        layout, 1000, lambda h, j, t: frames.append(h.sequence), SocketValues(0.2, 0.1, 65536), 1.0
    )
    try:
        assert link.connect(HOST, box.feed.port, 1.0)[0]
        for sequence in (0, 1, 4, 5, 9):
            box.frame(sequence)
        wait_for(lambda: len(frames) == 5, 5, "five frames")
        assert link.lost_frames == 5
        box.frame(0)  # a reboot starts again from 0: nothing lost
        wait_for(lambda: len(frames) == 6, 5, "the frame after the reboot")
        assert link.lost_frames == 5
    finally:
        link.close()


def test_the_node_keeps_its_ros_clock_after_a_connect(ros, box):
    node, listener = build(box.path), probe()
    with ros.running(node, listener):
        assert connect(listener, 1).success
        assert isinstance(node.get_clock(), Clock)
