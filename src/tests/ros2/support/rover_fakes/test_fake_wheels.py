"""The fake wheels node: four boards on can/<w>/tx and can/<w>/rx, answering as the firmware."""

import pytest
from rclpy.parameter import Parameter
from rover_configs import ConfigLoader
from rover_fakes.wheels.fake_wheels_node import FakeWheelsNode
from rover_msgs.msg import CanFrame

pytestmark = pytest.mark.ros


class Sink:
    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


WHEELS = ("fr", "fl", "br", "bl")


def fake_wheels(**values):
    """The fake wheels node with the board topics of configs/can/boards.yaml, then values."""
    config = ConfigLoader().load()
    topics = {"rx_topic": config.topic_pattern("rx"), "tx_topic": config.topic_pattern("tx")}
    overrides = [Parameter(name, value=value) for name, value in {**topics, **values}.items()]
    return FakeWheelsNode(parameter_overrides=overrides)


def clocked(node, now=100.0):
    """The node with a clock the test sets, and the frames it sends caught."""
    node.now = now
    node._seconds = lambda: node.now
    node.frames_out = {w: Sink() for w in node.frames_out}
    return node


def frame_to(node, wheel, kind, data):
    """A frame of the board nodes to `wheel`, as it comes on can/<wheel>/tx."""
    msg = CanFrame(node_id=node.boards[wheel].node_id, type=kind, length=len(data))
    msg.data = list(bytes(data).ljust(8, b"\0"))
    return msg


def request(node, wheel, first=3, second=4):
    board = node.boards[wheel]
    node.on_frame(wheel, frame_to(node, wheel, board.type_of("heartbeat"), bytes([first, second])))


def state_bits(node, wheel):
    """{bit name: set} of the newest heartbeat reply of a board."""
    board = node.boards[wheel]
    reply = board.can.frame("heartbeat_reply")
    sent = [m for m in node.frames_out[wheel].msgs if m.type == reply.type][-1]
    state = reply.decode(bytes(sent.data[: sent.length]))["state"]
    return {name: bool(int(state) >> bit & 1) for name, bit in board.settings["state_bits"].items()}


def test_each_wheel_has_its_own_rx_and_tx_topic(ros):
    node = fake_wheels()
    try:
        assert {w: p.topic_name for w, p in node.frames_out.items()} == {
            w: f"/can/{w}/rx" for w in WHEELS
        }
        subscribed = {
            name
            for name, _ in node.get_subscriber_names_and_types_by_node(
                node.get_name(), node.get_namespace()
            )
        }
        assert {f"/can/{w}/tx" for w in WHEELS} <= subscribed
    finally:
        node.destroy_node()


def test_a_heartbeat_request_is_answered_on_the_rx_topic_of_its_board_only(ros):
    node = clocked(fake_wheels())
    try:
        request(node, "bl", 3, 4)
        sent = {w: sink.msgs for w, sink in node.frames_out.items()}
        assert [w for w, msgs in sent.items() if msgs] == ["bl"]
        (reply,) = sent["bl"]
        board = node.boards["bl"]
        assert (reply.node_id, reply.type) == (board.node_id, board.type_of("heartbeat_reply"))
        values = board.can.frame("heartbeat_reply").decode(bytes(reply.data[: reply.length]))
        assert values["sum"] == 7 and values["config_hash"] == board.hash
    finally:
        node.destroy_node()


def test_a_motors_frame_reaches_only_its_board(ros):
    node = clocked(fake_wheels())
    try:
        before = {w: b.sequence for w, b in node.boards.items()}
        frame = node.boards["br"].can.frame("motors")
        data = frame.encode(**{"motor2.duty": 0.5, "motor1.duty": 0.0, "sequence": 7})
        node.on_frame("br", frame_to(node, "br", frame.type, data))
        assert {w for w, b in node.boards.items() if b.sequence != before[w]} == {"br"}
        assert node.boards["br"].duty == (pytest.approx(0.5), 0.0)
    finally:
        node.destroy_node()


def test_a_frame_with_another_node_id_is_ignored(ros):
    node = clocked(fake_wheels())
    try:
        board = node.boards["fr"]
        msg = frame_to(node, "fr", board.type_of("heartbeat"), bytes([1, 2]))
        msg.node_id += 1
        node.on_frame("fr", msg)
        assert node.frames_out["fr"].msgs == []
    finally:
        node.destroy_node()


def test_a_missing_name_is_refused_and_names_the_file(ros):
    with pytest.raises(ValueError, match=r"configs/can/boards\.yaml"):
        FakeWheelsNode()


def test_a_topic_without_the_wheel_is_refused(ros):
    with pytest.raises(ValueError, match=r"\{device\}"):
        fake_wheels(rx_topic="can/rx")


def test_a_rebooted_board_reports_restarted_until_a_while_after_its_first_reply(ros):
    node = clocked(fake_wheels())
    try:
        hold = node.boards["fl"].settings["restarted_hold"]
        for board in node.boards.values():
            board.reboot()
        request(node, "fl")  # the first reply after the boot
        assert state_bits(node, "fl")["restarted"]
        node.now += hold + 0.1
        request(node, "fl")
        assert not state_bits(node, "fl")["restarted"]
        node.boards["fl"].reboot()
        request(node, "fl")
        assert state_bits(node, "fl")["restarted"]
    finally:
        node.destroy_node()


def test_the_motors_time_out_when_no_frame_comes(ros):
    node = clocked(fake_wheels())
    try:
        frame = node.boards["fr"].can.frame("motors")
        data = frame.encode(**{"motor2.duty": 0.4, "motor1.duty": 0.0, "sequence": 1})
        node.on_frame("fr", frame_to(node, "fr", frame.type, data))
        request(node, "fr")
        assert not state_bits(node, "fr")["motors_timed_out"]
        node.now += frame.timeout + 0.1
        request(node, "fr")
        assert state_bits(node, "fr")["motors_timed_out"]
    finally:
        node.destroy_node()


def test_a_silent_board_sends_nothing(ros):
    node = clocked(fake_wheels())
    try:
        node.boards["fr"].silent = True
        request(node, "fr")
        node.send_sensors()
        assert node.frames_out["fr"].msgs == []
        assert [len(s.msgs) for w, s in node.frames_out.items() if w != "fr"] == [2, 2, 2]
    finally:
        node.destroy_node()


def test_the_two_sensor_frames_come_from_every_board(ros):
    node = clocked(fake_wheels())
    try:
        node.send_sensors()
        for wheel, sink in node.frames_out.items():
            board = node.boards[wheel]
            expected = [board.type_of("motor1_sensors"), board.type_of("motor2_sensors")]
            assert [(m.node_id, m.type) for m in sink.msgs] == [
                (board.node_id, kind) for kind in expected
            ]
    finally:
        node.destroy_node()


def test_a_steering_angle_at_the_end_shows_in_the_limit_bit_of_the_steering_frame(ros):
    node = clocked(fake_wheels())
    try:
        board = node.boards["fr"]
        board.steer.pos = board.limit_angle + 0.001
        node.simulate()
        node.send_sensors()
        sensors = board.can.frame("motor1_sensors")
        (frame,) = (m for m in node.frames_out["fr"].msgs if m.type == sensors.type)
        values = sensors.decode(bytes(frame.data[: frame.length]))
        assert (values["motor1.limit1"], values["motor1.limit2"]) == (0, 1)
    finally:
        node.destroy_node()
