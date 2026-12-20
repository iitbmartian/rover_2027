"""Fake boards on vcan0 that behave as the board firmware does: what they answer, when they send,
and their quirks. Frame bytes are built the way the firmware builds them."""

import threading
import time

from can_boards import SHIFT, Boards, can_id  # the raw socket of the driver's tests
from configs_values import CONFIG, node_id
from rover_fakes.wheels.wheel_board import FakeWheelBoard

# every STM32 board runs the same firmware, so all of them answer and send alike
STM32 = ("fr", "fl", "br", "bl", "wrist", "base", "gripper")
WHEELS = tuple(node_id(w) for w in STM32[:4])
STM32_NODES = tuple(node_id(name) for name in STM32)
WRIST, BASE, GRIPPER = node_id("wrist"), node_id("base"), node_id("gripper")
PERIODS = {  # s between the readings of every board
    "stm32": CONFIG.can_class("stm32").frame("motor1_sensors").period,
}


def release_brake(probe, period=0.5):
    """Publish safety/brake as released on a timer, as the brake node does at 2 Hz.

    The command muxes are the ones that read the brake; this one makes the released state explicit
    for the tests that send commands.

    Example:
        >>> release_brake(probe)  # doctest: +SKIP
    """
    from std_msgs.msg import Bool

    released = probe.create_publisher(Bool, "safety/brake", 10)
    probe.create_timer(period, lambda: released.publish(Bool(data=False)))


class FirmwareBoards(Boards):
    def __init__(self):
        self.boards = {node_id(name): FakeWheelBoard(name) for name in STM32}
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
        if node in self.boards:
            self.boards[node].reboot()
        self.silent.discard(node)

    def _put(self, node, kind, data):
        if node not in self.silent:
            self.send(can_id(node, kind), data)

    def _answer(self, ident, data):
        node, got = ident >> SHIFT, ident & (1 << SHIFT) - 1
        if node in self.boards and node not in self.silent:  # off: it hears nothing
            for frame_type, reply in self.boards[node].receive(got, data, time.monotonic()):
                self._put(node, frame_type, reply)

    def limit(self, left, right):
        """The limit switches of the link base change: its motor 1 reports them in every frame.
        limit1 (left) is the end of a negative duty, limit2 (right) of a positive one."""
        board = self.boards[BASE]
        end = board.limit_angle + 0.005
        board.steer.pos = -end if left else end if right else 0.0
        board.steer.vel = 0.0

    def _run(self):
        due = 0.0
        last = time.monotonic()
        while not self._done.wait(0.002):
            rows = self.rows[self._seen :]
            self._seen += len(rows)
            for _, ident, data in rows:
                self._answer(ident, data)
            now = time.monotonic()
            for board in self.boards.values():
                board.step(min(now - last, 0.02), now)
            last = now
            if now >= due:
                due = now + PERIODS["stm32"]
                self._readings("stm32")

    def _readings(self, board_class):
        """Both sensor frames of every board of a class, now."""
        now = time.monotonic()
        for node, board in self.boards.items():
            for frame in board.sensors(now):
                self._put(node, *frame)
