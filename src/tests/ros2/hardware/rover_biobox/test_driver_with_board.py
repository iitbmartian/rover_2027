"""biobox_driver against the board's own logic: biobox_logic.cpp built for the PC by host.cpp.

The host board serves the control socket. It does not serve the feed, so a small server here sends
frames whose headers the board's code builds (host.encode("feed_header", ...)).
"""

import socket
import threading
from contextlib import ExitStack

import pytest
import yaml
from board_tests.codec import REPO
from board_tests.host import HostBoard
from board_tests.links import RunningBoard
from board_tests.manifest import Catalogue
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from rover_biobox.biobox_driver.biobox_driver_node import BioboxDriverNode
from rover_biobox.settings import PackageFiles
from rover_configs import BoardFile
from rover_msgs.msg import BioboxOutputs
from rover_msgs.srv import ConnectBox
from rover_test_utils import Probe, wait_for
from sensor_msgs.msg import CompressedImage

pytestmark = pytest.mark.ros

HOST = "127.0.0.1"
JPEG = b"\xff\xd8board frame\xff\xd9"
MARGIN_S = 0.5  # beyond the board's command timeout


class FeedServer:
    """The feed port: accepts the driver and sends what send() is given."""

    def __init__(self):
        self._server = socket.create_server((HOST, 0))
        self.port = self._server.getsockname()[1]
        self.client = None
        threading.Thread(target=self._accept, daemon=True).start()

    def _accept(self):
        try:
            self.client = self._server.accept()[0]
        except OSError:
            pass  # closed before the driver came

    def send(self, data):
        wait_for(lambda: self.client, 5, "the driver on the feed port")
        self.client.sendall(data)

    def close(self):
        if self.client:
            self.client.close()
        self._server.close()


@pytest.fixture
def board(tmp_path):
    """The running host board, the feed server and a board file with their ports.

    Skips, with the reason, when the board's logic cannot be built here (no compiler).
    """
    host = HostBoard(Catalogue.of_repository(REPO).board("biobox"))
    running = RunningBoard(host, "tcp")
    feed = FeedServer()
    values = yaml.safe_load(open(BoardFile.load().path, encoding="utf-8"))
    values["biobox"]["ros__parameters"]["feed_port"] = feed.port
    values["biobox"]["ros__parameters"]["control_port"] = running.port
    path = tmp_path / "biobox.yaml"
    path.write_text(yaml.safe_dump(values), encoding="utf-8")
    try:
        yield host, feed, str(path)
    finally:
        feed.close()
        running.close()


@pytest.fixture
def driver(ros, board):
    """biobox_driver connected to box 1 on the host board, a probe that listens to it, a command
    function and kill(), which ends the driver as a crash would: node gone, sockets closed."""
    host, feed, path = board
    overrides = [Parameter("board_file", value=path), Parameter("retry_delay", value=0.2)]
    node = BioboxDriverNode(
        cli_args=PackageFiles().cli_args("biobox_driver"), parameter_overrides=overrides
    )
    probe = Probe("board_probe")
    probe.listen(
        "feed", CompressedImage, QoSProfile(depth=5, reliability=QoSReliabilityPolicy.BEST_EFFORT)
    )
    probe.listen("biobox/board_state", BioboxOutputs)
    commands = probe.create_publisher(BioboxOutputs, "relay_commands", 10)
    with ros.running(probe), ExitStack() as node_running:
        node_running.enter_context(ros.running(node))
        request = ConnectBox.Request(box=1, address=HOST)
        answer = probe.call(ConnectBox, "biobox/connect_box", request)
        assert answer.success, answer.message
        yield (
            host,
            probe,
            lambda led, peltier: commands.publish(BioboxOutputs(box=1, led=led, peltier=peltier)),
            node_running.close,
            feed,
        )


def states(probe):
    return [(s.box, s.led, s.peltier, s.confirmed) for s in probe.messages("biobox/board_state")]


def test_a_command_switches_the_board_and_is_confirmed(driver):
    host, probe, command, _, _ = driver
    command(True, True)
    wait_for(lambda: (host.output("led"), host.output("peltier")) == (1.0, 1.0), 5, "the outputs")
    wait_for(lambda: (1, True, True, True) in states(probe), 5, "the confirming board_state")


def test_a_command_that_changes_nothing_still_gets_a_board_state(driver):
    _, probe, command, _, _ = driver
    probe.wait_for_messages("biobox/board_state", 1)  # the state the connect asked for
    before = probe.count("biobox/board_state")
    command(False, False)  # the board starts off: no change, so only the state_request answers
    wait_for(lambda: probe.count("biobox/board_state") > before, 5, "a board_state")
    assert states(probe)[-1] == (1, False, False, True)


def test_a_frame_with_the_board_header_is_published(driver):
    host, probe, _, _, feed = driver
    feed.send(host.encode("feed_header", [5000, 0, len(JPEG)]) + JPEG)
    frame = probe.wait_for_messages("feed", 1)[-1]
    assert (frame.format, bytes(frame.data)) == ("jpeg", JPEG)


def test_a_killed_driver_leaves_the_peltier_off_after_the_timeout(driver):
    host, _, command, kill, _ = driver
    command(False, True)
    wait_for(lambda: host.output("peltier") == 1.0, 5, "the Peltier on")
    kill()
    assert host.output("peltier") == 1.0  # on until the board's own timeout
    # The board's time. This reads a private attribute of board_tests' HostBoard (host.py): it
    # counts the board's ms from _zero, so moving _zero back moves the board on by that much.
    timeout_s = BoardFile.load().require("command_timeout")
    host._zero -= timeout_s + MARGIN_S
    wait_for(lambda: host.output("peltier") == 0.0, 5, "the Peltier off after its timeout")
