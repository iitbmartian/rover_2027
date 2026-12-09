"""Fake boards on vcan0 that behave as the board firmware does: what they answer, when they send,
and their quirks. Frame bytes are built the way the firmware builds them."""

import struct
import threading
import time

from can_boards import SHIFT, Boards, can_id  # the raw socket of the driver's tests
from configs_values import CONFIG, kind, node_id
from rover_fakes.wheels.wheel_board import FakeWheelBoard

WHEELS = tuple(node_id(w) for w in ("fr", "fl", "br", "bl"))
WRIST, BASE, GRIPPER = node_id("wrist"), node_id("base"), node_id("gripper")
PERIODS = {  # s between readings
    board: CONFIG.can_class(name).frame(frame).period
    for board, name, frame in (
        ("wheel", "wheel", "sensors"),
        ("wrist", "wrist", "feedback"),
        ("base", "base", "feedback"),
        ("gripper", "gripper", "feedback"),
    )
}


def release_estop(probe, period=0.5):
    """Publish safety/estop as released on a timer, as the estop node does at 2 Hz.

    The arm boards count a missing e-stop message as an e-stop after estop_timeout (1.5 s) and
    answer every command with a stop, so a test that sends them commands needs a publisher. The
    wheel node does not obey the e-stop as shipped (obey_estop false in wheels.yaml).

    Example:
        >>> release_estop(probe)  # doctest: +SKIP
    """
    from std_msgs.msg import Bool

    released = probe.create_publisher(Bool, "safety/estop", 10)
    probe.create_timer(period, lambda: released.publish(Bool(data=False)))


class FirmwareBoards(Boards):
    def __init__(self):
        self.started = False  # the gripper streams only after its start message
        self.wheels = {node_id(w): FakeWheelBoard(w) for w in ("fr", "fl", "br", "bl")}
        self.silent = set()  # nodes that are off
        self._done = threading.Event()
        super().__init__()
        self._seen = 0
        self._worker = threading.Thread(target=self._run, daemon=True)
        self._worker.start()

    def close(self):
        self._done.set()
        self._worker.join(timeout=2)
        super().close()

    def power_off(self, node):
        """The board is off: it sends and hears nothing. Frames sent to it stay on the bus only."""
        self.silent.add(node)

    def power_on(self, node):
        """The board starts again: motors at zero, no command known, as after a reset."""
        if node in self.wheels:
            self.wheels[node].reboot()
        self.silent.discard(node)

    def _put(self, node, kind, data):
        if node not in self.silent:
            self.send(can_id(node, kind), data)

    def _answer(self, ident, data):
        node, got = ident >> SHIFT, ident & (1 << SHIFT) - 1
        total = (data[0] + data[1]) if len(data) >= 2 else 0
        if node in WHEELS:
            if node in self.silent:
                return  # off: it hears nothing
            for frame_type, reply in self.wheels[node].receive(got, data, time.monotonic()):
                self._put(node, frame_type, reply)
        elif node == WRIST and got == kind("wrist", "heartbeat"):
            self._put(node, kind("wrist", "heartbeat_reply"), struct.pack("<H", total))
        elif node == BASE and got == kind("base", "heartbeat"):
            self._put(node, kind("base", "heartbeat_reply"), bytes([total & 0xFF]))  # a uint8 sum
        elif node == GRIPPER:
            if got == kind("gripper", "heartbeat"):
                self._put(node, kind("gripper", "heartbeat_reply"), bytes([total & 0xFF]))
            elif got == kind("gripper", "start"):
                self.started = True
            elif got == kind("gripper", "sensor_check") and not self.started:
                self._readings("gripper")  # answered with a readings frame

    def _readings(self, board):
        if board == "wheel":
            for node, wheel in self.wheels.items():
                self._put(node, *wheel.sensors())
        elif board == "wrist":
            self._put(
                WRIST, kind("wrist", "feedback"), struct.pack("<HHHH", 0x1234, 0xFFFF, 4095, 513)
            )
        elif board == "base":
            self._put(BASE, kind("base", "feedback"), struct.pack("<HHH", 0xBEEF, 4999, 2748))
        else:
            self._put(GRIPPER, kind("gripper", "feedback"), bytes([0x34, 0xFF, 0xBC, 0x01, 0]))

    def limit(self, left, right):
        """The base reports a limit switch change."""
        self._put(BASE, kind("base", "limit"), bytes([left, right]))

    def _run(self):
        due = dict.fromkeys(PERIODS, 0.0)
        last = time.monotonic()
        while not self._done.wait(0.002):
            rows = self.rows[self._seen :]
            self._seen += len(rows)
            for _, ident, data in rows:
                self._answer(ident, data)
            now = time.monotonic()
            for node, wheel in self.wheels.items():
                for frame in wheel.step(min(now - last, 0.02), now):
                    self._put(node, *frame)
            last = now
            for board, period in PERIODS.items():
                if now >= due[board]:
                    due[board] = now + period
                    if board != "gripper" or self.started:
                        self._readings(board)
