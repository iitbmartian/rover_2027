"""The wire between the board on the PC and the ROS driver: virtual CAN, UDP or TCP."""

import select
import socket
import struct
import threading
from pathlib import Path

FRAME = struct.Struct("=IB3x8s")  # struct can_frame
CHANNEL = "vcan0"
WAIT = 0.005  # s between two runs of the board's main loop


def have_can():
    try:
        with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as s:
            s.bind((CHANNEL,))
        return Path(f"/sys/class/net/{CHANNEL}/operstate").read_text().strip() != "down"
    except (AttributeError, OSError):
        return False


def readable(sock):
    return bool(select.select([sock], [], [], WAIT)[0])


class CanLink:
    port = 0

    def __init__(self):
        self._sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self._sock.bind((CHANNEL,))

    def receive(self):
        if not readable(self._sock):
            return []
        ident, length, data = FRAME.unpack(self._sock.recv(FRAME.size))
        return [(ident, data[:length])]

    def send(self, ident, data):
        self._sock.send(FRAME.pack(ident, len(data), data.ljust(8, b"\0")))

    def close(self):
        self._sock.close()


class UdpLink:
    """The board listens and answers whoever sent last, as a Wi-Fi board does."""

    def __init__(self):
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.bind(("127.0.0.1", 0))
        self.port = self._sock.getsockname()[1]
        self._peer = None

    def receive(self):
        if not readable(self._sock):
            return []
        data, self._peer = self._sock.recvfrom(2048)
        return [(0, data)]

    def send(self, ident, data):
        if self._peer:
            self._sock.sendto(data, self._peer)

    def close(self):
        self._sock.close()


class TcpLink:
    """The board is the server, one client at a time. A lost client leaves the board running."""

    def __init__(self):
        self._server = socket.create_server(("127.0.0.1", 0))
        self.port = self._server.getsockname()[1]
        self._client = None

    def receive(self):
        if self._client is None:
            if readable(self._server):
                self._client = self._server.accept()[0]
            return []
        if not readable(self._client):
            return []
        try:
            data = self._client.recv(2048)
        except ConnectionError:
            data = b""
        if not data:
            self._drop()
            return []
        return [(0, data)]

    def send(self, ident, data):
        if self._client:
            try:
                self._client.sendall(data)
            except ConnectionError:
                self._drop()

    def _drop(self):
        self._client.close()
        self._client = None

    def close(self):
        if self._client:
            self._drop()
        self._server.close()


LINKS = {"can": CanLink, "udp": UdpLink, "tcp": TcpLink}


class RunningBoard:
    """The board's main loop in a thread, on a link."""

    def __init__(self, host, kind):
        self.host = host
        self._link = LINKS[kind]()
        self.port = self._link.port
        self._done = threading.Event()
        host.start(kind)
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        while not self._done.is_set():
            for ident, data in self._link.receive():
                self.host.receive(ident, data)
            for ident, data in self.host.tick():
                self._link.send(ident, data)

    def close(self):
        self._done.set()
        self._thread.join(timeout=2)
        self._link.close()
