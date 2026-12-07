"""The talk test of a board: its logic on the PC against the real ROS driver."""

import time

import pytest

from board_tests.codec import RosCodec
from board_tests.compiler import require
from board_tests.host import HostBoard
from board_tests.links import RunningBoard, have_can
from board_tests.suites import BoardSuite

RESEND = 0.02  # s between two commands while the board is being driven
MARGIN = 0.5  # s allowed beyond the command timeout


class TalkSuite(BoardSuite):
    """`talk:` of board.yaml says what to send and what to expect:

    talk:
      command: {message: drive, values: {speed: 10}}   # the output `speed` follows
      safe: {speed: 0}                                 # outputs of a stopped board
      request: {message: ping, values: {token: 7}, reply: status, expect: {token: 7}}
    """

    link = None  # board.yaml's link unless a subclass says otherwise

    def make_driver(self, board_port):
        """CAN boards use can_bus. A Wi-Fi board returns its own RosDriver here."""
        from board_tests.drivers import BUS_FILE, CanBusDriver

        can = self.board.data.get("can") or {}
        bus_file = self.root / can["bus_file"] if "bus_file" in can else BUS_FILE
        node_id = self.board.settings["NODE_ID"]["value"]
        return CanBusDriver(can.get("device", self.name), node_id, bus_file)

    @pytest.fixture(scope="class")
    def host(self):
        return HostBoard(self.board)

    @pytest.fixture(scope="class")
    def codec(self):
        return RosCodec()

    @pytest.fixture
    def talk(self, host):
        kind = self.link or self.board.link
        if kind == "can":
            require(have_can(), "no vcan0 interface", "BUS_TESTS_REQUIRED")
        running = RunningBoard(host, kind)
        driver = None
        try:
            driver = self.make_driver(running.port)
            driver.start()
            yield host, driver
        finally:
            if driver:
                driver.close()
            running.close()

    @property
    def timeout(self):
        return self.board.settings["COMMAND_TIMEOUT_MS"]["value"] / 1000

    def _data(self, codec, part):
        layout = self.layout(part["message"])
        return layout, codec.encode(layout, [part["values"][f.name] for f in layout.fields])

    def _shows(self, host, outputs):
        return all(host.output(n) == pytest.approx(v) for n, v in outputs.items())

    def _drive(self, talk, codec, seconds):
        """Command until the board follows, then for this long, during which it must hold."""
        host, driver = talk
        command = self.board.data["talk"]["command"]
        layout, data = self._data(codec, command)
        give_up = time.monotonic() + 5
        until = None
        while until is None or time.monotonic() < until:
            driver.send(layout, data)
            driver.spin(RESEND)
            shows = self._shows(host, command["values"])
            if until is None:
                assert time.monotonic() < give_up, "the command never reached the board"
                until = time.monotonic() + seconds if shows else None
            else:
                assert shows, "the board left the command while still commanded"

    def _stops(self, talk):
        host, driver = talk
        safe = self.board.data["talk"]["safe"]
        end = time.monotonic() + self.timeout + MARGIN
        while not self._shows(host, safe):
            assert time.monotonic() < end, f"still moving {self.timeout + MARGIN} s later"
            driver.spin(RESEND)

    def test_a_command_reaches_the_board_and_holds(self, talk, codec):
        self._drive(talk, codec, 3 * self.timeout)

    def test_the_reply_reaches_ros(self, talk, codec):
        _, driver = talk
        request = self.board.data["talk"]["request"]
        layout, data = self._data(codec, request)
        reply = self.layout(request["reply"])
        wanted = [request["expect"][f.name] for f in reply.fields]
        end = time.monotonic() + 5
        while time.monotonic() < end:
            driver.send(layout, data)
            driver.spin(RESEND)
            got = [codec.decode(reply, d) for kind, d in driver.received if kind == reply.type]
            if wanted in got:
                return
        pytest.fail(f"no {reply.name} with {wanted}, got {driver.received[-5:]}")

    def test_silence_stops_the_board(self, talk, codec):
        self._drive(talk, codec, 0)
        self._stops(talk)

    @pytest.mark.parametrize("kill", [False, True], ids=["stopped", "killed"])
    def test_a_driver_that_ends_stops_the_board(self, talk, codec, kill):
        self._drive(talk, codec, 0)
        talk[1].stop(kill=kill)
        self._stops(talk)
