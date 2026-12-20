"""biobox_driver: the thin ROS driver of one biobox board at a time.

Feed half: each frame on the feed socket is published on `feed`, stamped by BoardClock. Control
half: each `relay_commands` message for the connected box becomes one relay_command packet, and
each state packet from the board is published on `board_state`. `connect_box` switches the box.
The board sends a state only on connect, on a change and for a state_request, so the driver
requests one after each connect and each command (tokens 1 to 255; 0 is the board's unasked one).
It connects to no box at start and makes no decisions: box_supervisor repeats the Peltier command.
On exit nothing is sent: the board's own 10 s command timeout switches the Peltier off.
"""

import threading

from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from rover_configs import BoardFile
from rover_msgs.msg import BioboxOutputs
from rover_msgs.srv import ConnectBox
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from rover_node_kit.node.runner import NodeProcess
from sensor_msgs.msg import CompressedImage

from rover_biobox.biobox_driver.board_clock import BoardClock
from rover_biobox.biobox_driver.control_link import ControlLink
from rover_biobox.biobox_driver.feed_layout import FeedLayout
from rover_biobox.biobox_driver.feed_link import FeedLink, SocketValues
from rover_biobox.settings import PackageFiles

NUMBERS = ("connect_timeout", "retry_delay", "read_timeout", "max_jpeg_bytes", "poll_period")
NUMBERS += ("read_bytes", "qos.feed_depth", "qos.state_depth", "qos.command_depth")


class BioboxDriverNode(Node):
    """Serves connect_box, publishes feed and board_state, subscribes relay_commands.

    The socket threads call back into this node; the connected box and its links sit behind a
    lock, and a callback of a replaced connection publishes nothing.
    Example:
        ros2 run rover_biobox biobox_driver --ros-args \
            --params-file configs/bio/nodes/biobox_driver.yaml
    """

    def __init__(self, **node_kwargs):
        super().__init__("biobox_driver", **node_kwargs)
        read = RequiredSettings(self, PackageFiles.source(self.get_name())).read
        self._board = BoardFile.load(read("board_file") or None).values
        self._connect_timeout = float(read("connect_timeout"))  # s
        self._socket_values = SocketValues(
            float(read("retry_delay")), float(read("poll_period")), int(read("read_bytes"))
        )
        self._read_timeout = float(read("read_timeout"))  # s
        self._max_jpeg_bytes = int(read("max_jpeg_bytes"))
        self._frame_id = str(read("frame_id"))
        depths = [int(read(f"qos.{name}_depth")) for name in ("feed", "state", "command")]
        NodeParameters.guard(self, NUMBERS, positive=NUMBERS, fixed=(*NUMBERS, "board_file"))
        self._layout = FeedLayout.from_board(self._board)
        self._lock = threading.Lock()
        self._box = 0  # 0: no box
        self._generation = 0  # counts connects; callbacks of an older one are dropped
        self._links = ()
        self._board_clock = BoardClock(self._layout.capture_wrap_ms)
        self._lost_frames = 0  # lost frames of the connected box, as last logged
        self._token = 0  # the last state_request token sent
        self._connect_topics(*depths)
        self.create_service(ConnectBox, "connect_box", self._on_connect_box)

    def _connect_topics(self, feed_depth, state_depth, command_depth):
        feed_qos = QoSProfile(depth=feed_depth, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        reliable = QoSReliabilityPolicy.RELIABLE
        self._feed = self.create_publisher(CompressedImage, "feed", feed_qos)
        state_qos = QoSProfile(depth=state_depth, reliability=reliable)
        self._state = self.create_publisher(BioboxOutputs, "board_state", state_qos)
        command_qos = QoSProfile(depth=command_depth, reliability=reliable)
        self.create_subscription(BioboxOutputs, "relay_commands", self._on_command, command_qos)

    def _on_connect_box(self, request, response):
        """Close the old box, then connect both sockets of the new one."""
        self._close_links()
        generation = self._generation
        feed = FeedLink(
            self._layout,
            self._max_jpeg_bytes,
            lambda h, j, t: self._on_frame(generation, h, j, t),
            self._socket_values,
            self._read_timeout,
            self._log_change,
        )
        control = ControlLink(
            self._board,
            lambda token, led, peltier: self._on_board_state(generation, led, peltier),
            self._socket_values,
            self._log_change,
        )
        response.success, response.message = self._connect(request, feed, control)
        self.get_logger().info(f"connect_box {request.box}: {response.message}")
        return response

    def _connect(self, request, feed, control):
        ports = (self._layout.port, int(self._board["control_port"]))
        for link, port in zip((feed, control), ports, strict=True):
            ok, message = link.connect(request.address, port, self._connect_timeout)
            if not ok:
                feed.close()
                control.close()
                return False, message
        with self._lock:
            self._box, self._links = request.box, (feed, control)
        self._request_state(control)
        return True, f"box {request.box} connected at {request.address}"

    def _close_links(self):
        with self._lock:
            links, self._links, self._box = self._links, (), 0
            self._generation += 1
            # fresh before the next box's link can deliver a frame
            self._board_clock, self._lost_frames = BoardClock(self._layout.capture_wrap_ms), 0
        for link in links:
            link.close()

    def _on_frame(self, generation, header, jpeg, arrival_s):
        with self._lock:
            if generation != self._generation:
                return
            stamp = self._board_clock.stamp(header.capture_ms, header.sequence, arrival_s)
            lost = self._links[0].lost_frames if self._links else 0
        if lost > self._lost_frames:
            self.get_logger().warn(f"{lost - self._lost_frames} feed frames lost")
            self._lost_frames = lost
        message = CompressedImage(format="jpeg", data=jpeg)
        message.header.frame_id = self._frame_id
        message.header.stamp.sec = int(stamp)
        message.header.stamp.nanosec = int((stamp % 1.0) * 1e9)
        self._feed.publish(message)

    def _on_board_state(self, generation, led, peltier):
        with self._lock:
            if generation != self._generation:
                return
            box = self._box
        self._state.publish(BioboxOutputs(box=box, led=led, peltier=peltier, confirmed=True))

    def _on_command(self, message):
        with self._lock:
            box, links = self._box, self._links
        if not links or message.box != box:
            self.get_logger().warn(
                f"relay command for box {message.box} ignored: box {box} is connected"
            )
            return
        if not links[1].send(message.led, message.peltier):
            self.get_logger().warn(f"relay command for box {box} not sent: control socket down")
            return
        self._request_state(links[1])

    def _request_state(self, control):
        """Make the board report: it sends no state for a command that changes nothing."""
        with self._lock:
            self._token = self._token % 255 + 1
            token = self._token
        control.request_state(token)

    def _log_change(self, text):
        self.get_logger().info(text)

    def destroy_node(self):
        """Close both sockets; nothing is sent, the board's timeout makes the Peltier safe."""
        self._close_links()
        super().destroy_node()


def main():
    NodeProcess.run(BioboxDriverNode)


if __name__ == "__main__":
    main()
