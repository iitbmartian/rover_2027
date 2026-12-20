"""The feed socket of the biobox (port 5000), and the reconnecting socket thread both links use."""

import socket
import threading
import time
from dataclasses import dataclass

from rover_biobox.biobox_driver.frame_reader import FrameReader, OutOfStep


@dataclass(frozen=True)
class SocketValues:
    """How a link's socket thread runs, from configs/bio/nodes/biobox_driver.yaml."""

    retry_delay: float  # s between two connects after a drop
    poll_period: float  # s a read waits before it checks whether the link was closed
    read_bytes: int  # bytes asked of one read


class SocketThread:
    """One TCP client socket, read in its own thread. After a drop it connects again to the same
    address every values.retry_delay, until close().

    on_bytes(data) gets every read and may raise OutOfStep, which drops the connection.
    on_connected() runs on each new connection, before its first read. on_change(text) hears each
    drop and reconnect. silence_limit: s without a byte that count as a drop (None: no limit).
    """

    def __init__(self, name, on_bytes, on_connected, values, silence_limit=None, on_change=None):
        self._name = name
        self._on_bytes = on_bytes
        self._on_connected = on_connected
        self._values = values
        self._silence_limit = silence_limit
        self._on_change = on_change or (lambda text: None)
        self._lock = threading.Lock()
        self._sock = None
        self._stop = threading.Event()
        self._thread = None
        self._address = None
        self._timeout = None

    def connect(self, host, port, timeout):
        """Close any old connection and connect; (True, text) or (False, why)."""
        self.close()
        try:
            sock = socket.create_connection((host, port), timeout=timeout)
        except OSError as error:
            return False, f"{self._name} {host}:{port} did not connect: {error}"
        self._address, self._timeout = (host, port), timeout
        self._stop = threading.Event()
        self._use(sock, self._stop)
        self._thread = threading.Thread(target=self._run, args=(self._stop,), daemon=True)
        self._thread.start()
        return True, f"{self._name} connected to {host}:{port}"

    def send(self, data):
        """Send all of data; False when there is no connection or the send failed."""
        with self._lock:
            if self._sock is None:
                return False
            try:
                self._sock.sendall(data)
            except OSError:
                return False
            return True

    def close(self):
        """Close the socket and wait for the thread. No callback runs after this returns."""
        self._stop.set()
        self._close_socket()
        if self._thread is not None and self._thread is not threading.current_thread():
            self._thread.join()
        self._thread = None

    def _use(self, sock, stop):
        sock.settimeout(self._values.poll_period)
        with self._lock:
            if stop.is_set():
                sock.close()
                return
            self._sock = sock
        self._on_connected()

    def _close_socket(self):
        with self._lock:
            sock, self._sock = self._sock, None
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            sock.close()

    def _run(self, stop):
        while not stop.is_set():
            why = self._read_until_drop(stop)
            if stop.is_set():
                return
            self._close_socket()
            self._on_change(f"{self._name} dropped: {why}")
            self._reconnect(stop)

    def _read_until_drop(self, stop):
        sock = self._sock
        heard = time.monotonic()
        while not stop.is_set():
            try:
                data = sock.recv(self._values.read_bytes)
            except TimeoutError:
                if self._silence_limit and time.monotonic() - heard > self._silence_limit:
                    return f"nothing for {self._silence_limit} s"
                continue
            except OSError as error:
                return str(error)
            if not data:
                return "the board closed the socket"
            heard = time.monotonic()
            try:
                self._on_bytes(data)
            except OutOfStep as error:
                return f"out of step: {error}"
        return "closed"

    def _reconnect(self, stop):
        host, port = self._address
        while not stop.wait(self._values.retry_delay):
            try:
                sock = socket.create_connection(self._address, timeout=self._timeout)
            except OSError:
                continue
            self._use(sock, stop)
            if not stop.is_set():
                self._on_change(f"{self._name} connected again to {host}:{port}")
            return


class FeedLink:
    """The feed socket of one box: each whole frame goes to on_frame(header, jpeg, arrival_s),
    from the socket thread. arrival_s is time.time() when its last bytes were read.

    Example:
        link = FeedLink(layout, 1_000_000, on_frame, SocketValues(1.0, 0.1, 65536), 2.0)
        ok, message = link.connect("192.168.0.69", layout.port, timeout=3.0)
    """

    def __init__(self, layout, max_jpeg_bytes, on_frame, values, read_timeout, on_change=None):
        self._layout = layout
        self._max_jpeg_bytes = max_jpeg_bytes
        self._on_frame = on_frame
        self._reader = None
        self._sequence = None
        self._lost_frames = 0
        self._socket = SocketThread(
            "feed", self._read, self._new_reader, values, read_timeout, on_change
        )

    @property
    def lost_frames(self):
        """Frames the board counted that never arrived, from gaps in sequence."""
        return self._lost_frames

    def connect(self, host, port, timeout):
        """Connect to the board; (True, text) once connected, (False, why) otherwise."""
        return self._socket.connect(host, port, timeout)

    def close(self):
        """Close the socket and stop the thread. No frame is delivered after this returns."""
        self._socket.close()

    def _new_reader(self):
        self._reader = FrameReader(self._layout, self._max_jpeg_bytes)

    def _read(self, data):
        arrival_s = time.time()
        for header, jpeg in self._reader.feed(data):
            self._count_gap(header.sequence)
            self._on_frame(header, jpeg, arrival_s)

    def _count_gap(self, sequence):
        if self._sequence is not None and sequence > self._sequence + 1:
            self._lost_frames += sequence - self._sequence - 1
        self._sequence = sequence
