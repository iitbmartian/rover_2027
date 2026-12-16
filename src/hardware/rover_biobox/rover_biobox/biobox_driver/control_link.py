"""The control socket of the biobox (port 5001): relay commands out, the board's state back.

Packets are [type, length, data] with the layouts of configs/bio/biobox.yaml. ControlPackets builds
and cuts them without a socket, ControlLink carries them on one.
"""

from rover_biobox.biobox_driver.feed_link import SocketThread
from rover_biobox.biobox_driver.frame_reader import OutOfStep


class ControlPackets:
    """Builds relay_command and state_request packets, and reads state packets from a stream.

    Example:
        packets = ControlPackets(BoardFile.load().values)
        packets.relay_command(True, False)  # b"\\x01\\x02\\x01\\x00"
        packets.feed(data)  # [(token, led, peltier), ...] of each whole state packet
    """

    def __init__(self, board_values):
        self._layouts = board_values
        self._state = board_values["state"]
        self._header_bytes = int(board_values["packet_header_bytes"])  # type and length
        self._data_max = int(board_values["packet_data_max"])  # more means out of step
        self._buffer = bytearray()

    def relay_command(self, led, peltier):
        """The packet that sets both outputs, each on (True) or off."""
        return self._packet("relay_command", led=int(bool(led)), peltier=int(bool(peltier)))

    def state_request(self, token):
        """The packet that asks for a state that repeats token (0 to 255)."""
        return self._packet("state_request", token=int(token))

    def feed(self, data):
        """Add data and return (token, led, peltier) of every whole state packet in it.

        Packets of another type, or a state of another length, are skipped. Raises OutOfStep for a
        length above packet_data_max of the board file.
        """
        self._buffer += data
        states = []
        size = self._header_bytes
        while len(self._buffer) >= size:
            kind, length = self._buffer[0], self._buffer[1]
            if length > self._data_max:
                raise OutOfStep(f"a control packet of length {length}, more than {self._data_max}")
            if len(self._buffer) < size + length:
                break
            body = bytes(self._buffer[size : size + length])
            del self._buffer[: size + length]
            if kind == self._state["type"] and length == self._state["length"]:
                states.append(self._read_state(body))
        return states

    def clear(self):
        """Forget a part packet, as on a new connection."""
        self._buffer.clear()

    def _packet(self, message, **fields):
        layout = self._layouts[message]
        data = bytearray(layout["length"])
        for name, value in fields.items():
            data[layout[name]["offset"]] = value
        return bytes([layout["type"], layout["length"], *data])

    def _read_state(self, body):
        def field(name):
            return body[self._state[name]["offset"]]

        return field("token"), bool(field("led")), bool(field("peltier"))


class ControlLink:
    """The control socket of one box, read in its own thread. After a drop it connects again.

    on_state(token, led, peltier) is called from the socket thread for each state packet.
    on_change(text) hears each drop and reconnect, for the log.

    Example:
        link = ControlLink(values, on_state, SocketValues(1.0, 0.1, 65536))
        ok, message = link.connect("192.168.0.69", 5001, timeout=3.0)
        link.send(led=True, peltier=False)
    """

    def __init__(self, board_values, on_state, socket_values, on_change=None):
        self._packets = ControlPackets(board_values)
        self._on_state = on_state
        self._socket = SocketThread(
            "control", self._read, self._packets.clear, socket_values, on_change=on_change
        )

    def connect(self, host, port, timeout):
        """Connect to the board; (True, text) once connected, (False, why) otherwise."""
        return self._socket.connect(host, port, timeout)

    def close(self):
        """Close the socket and stop the thread. No callback runs after this returns."""
        self._socket.close()

    def send(self, led, peltier):
        """Send one relay_command; False when the socket is down."""
        return self._socket.send(self._packets.relay_command(led, peltier))

    def request_state(self, token):
        """Ask the board for a state packet that repeats token; False when the socket is down."""
        return self._socket.send(self._packets.state_request(token))

    def _read(self, data):
        for token, led, peltier in self._packets.feed(data):
            self._on_state(token, led, peltier)
