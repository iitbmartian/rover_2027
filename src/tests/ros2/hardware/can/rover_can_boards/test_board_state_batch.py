"""A wheel board node publishes one state per cycle: motor1_sensors and motor2_sensors, sent by the
board every 10 ms, come out together on hw/fr/state, and a lost frame costs one cycle. A fake CAN
driver feeds can/fr/rx."""

import pytest
from board_case_nodes import can_frame
from board_node_files import board_argv, board_parameters
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rover_msgs.msg import BoardHeartbeat, CanFrame, Stm32BoardState
from rover_test_utils import NodeProcess, Probe, settle, wait_for

pytestmark = pytest.mark.ros

LATCHED = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
)
QUIET = 0.15  # s a node gets to answer a frame that should give nothing
STEER = bytes.fromhex("a50f409c0004ca01")  # current 1.5 A, encoder 40000, magnet 1024
DRIVE = bytes.fromhex("26e3faffffff0080")  # current -7.25 A, encoder 65530


class WheelSide(Probe):
    """The CAN driver's side of fr_board: feeds can/fr/rx and records hw/fr/state."""

    def __init__(self):
        super().__init__("fr_state_batch")
        self.feed = self.create_publisher(CanFrame, "can/fr/rx", 100)
        self.listen("hw/fr/state", Stm32BoardState, 100)
        self.listen("hw/fr/health", BoardHeartbeat, LATCHED)
        values = board_parameters("fr")
        self.node_id = values["node_id"]
        self.steer = values["rx.motor1_sensors.type"]
        self.drive = values["rx.motor2_sensors.type"]

    def ready(self):
        return bool(self.messages("hw/fr/health")) and self.feed.get_subscription_count() > 0

    def states(self):
        return self.messages("hw/fr/state")

    def send(self, kind, data, stamp):
        self.feed.publish(can_frame(self.node_id, kind, data, stamp))


@pytest.fixture
def wheel(ros, tmp_path):
    side = WheelSide()
    with ros.running(side), NodeProcess(board_argv("fr", tmp_path)) as node:
        wait_for(side.ready, 10.0, "fr_board")
        yield side
        assert node.alive(), node.output()


def test_both_sensor_frames_give_one_state_with_both_motors(wheel):
    wheel.send(wheel.steer, STEER, (7, 3))
    settle(QUIET)
    assert wheel.states() == []
    wheel.send(wheel.drive, DRIVE, (7, 4))
    wait_for(lambda: wheel.states(), 5.0, "the state")
    settle(QUIET)
    [state] = wheel.states()
    assert state.frame == "motor1_sensors,motor2_sensors"
    assert (state.motor1.current, state.motor1.encoder, state.motor1.magnet) == (1.5, 40000, 1024)
    assert (state.motor2.current, state.motor2.encoder) == (-7.25, 65530)
    assert (state.header.stamp.sec, state.header.stamp.nanosec) == (7, 4)
    assert (state.motor1.stamp.sec, state.motor1.stamp.nanosec) == (7, 3)


def test_the_frames_may_come_in_either_order(wheel):
    wheel.send(wheel.drive, DRIVE, (1, 0))
    wheel.send(wheel.steer, STEER, (1, 1))
    wait_for(lambda: wheel.states(), 5.0, "the state")
    settle(QUIET)
    [state] = wheel.states()
    assert state.frame == "motor2_sensors,motor1_sensors"


def test_cycles_give_one_state_each(wheel):
    for cycle in range(10):
        wheel.send(wheel.steer, STEER, (cycle, 0))
        wheel.send(wheel.drive, DRIVE, (cycle, 1))
    wait_for(lambda: len(wheel.states()) >= 10, 5.0, "ten states")
    settle(QUIET)
    assert len(wheel.states()) == 10


def test_a_lost_drive_frame_costs_one_cycle(wheel):
    wheel.send(wheel.steer, STEER, (2, 0))
    wheel.send(wheel.steer, STEER, (3, 0))  # the drive frame of the first cycle was lost
    wait_for(lambda: wheel.states(), 5.0, "the first cycle")
    settle(QUIET)
    [first] = wheel.states()
    assert first.frame == "motor1_sensors"
    assert (first.header.stamp.sec, first.header.stamp.nanosec) == (2, 0)
    wheel.send(wheel.drive, DRIVE, (3, 1))
    wait_for(lambda: len(wheel.states()) == 2, 5.0, "the second cycle")
    assert wheel.states()[-1].frame == "motor1_sensors,motor2_sensors"
