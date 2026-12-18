"""wheel_board: its logic on the PC against the ROS driver on vcan0."""

import itertools

import pytest
from board_tests.drivers import CanBusDriver
from board_tests.talk import TalkSuite

pytestmark = pytest.mark.ros


class Counting(CanBusDriver):
    """The driver, with the sequence of each motors frame counted up as wheel_boards counts it: the
    board ignores a repeated sequence."""

    sequence = itertools.cycle(range(1, 256))

    def send(self, layout, data):
        if layout.name == "motors":
            data = data[:4] + bytes([next(self.sequence)])
        super().send(layout, data)


class TestTalk(TalkSuite):
    name = "wheel_board"

    def make_driver(self, board_port):
        return Counting("fl", self.board.settings["NODE_ID"]["value"])

    def _shows(self, host, outputs):
        """The sequence of a command is not an output of the board."""
        motors = {name: value for name, value in outputs.items() if name != "sequence"}
        return super()._shows(host, motors)
