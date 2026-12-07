"""A board's portable sources and host.cpp, built for the PC and called through host_abi.h."""

import ctypes
import threading
import time

from board_tests.compiler import HERE, shared_library

MOST = 64


class HostBoard:
    """host = HostBoard(board); host.start("udp"); host.receive(0, packet); host.output("speed")."""

    def __init__(self, board):
        sources = [board.folder / s for s in board.sources] + [board.suite / "host.cpp"]
        self._lib = ctypes.CDLL(str(shared_library(board.name, sources, [board.folder, HERE])))
        self._lib.board_output.restype = ctypes.c_double
        self._lock = threading.Lock()
        self._zero = time.monotonic()

    def _now(self):
        return ctypes.c_uint32(int((time.monotonic() - self._zero) * 1000))

    def start(self, link):
        with self._lock:
            self._lib.board_start(link.encode(), self._now())

    def receive(self, ident, data):
        with self._lock:
            self._lib.board_receive(ctypes.c_uint32(ident), bytes(data), len(data), self._now())

    def tick(self):
        """Run the main loop once and return [(id, bytes)] to send."""
        with self._lock:
            self._lib.board_tick(self._now())
            out, ident = [], ctypes.c_uint32()
            data = ctypes.create_string_buffer(MOST)
            while (length := self._lib.board_take(ctypes.byref(ident), data)) >= 0:
                out.append((ident.value, data.raw[:length]))
            return out

    def output(self, name):
        with self._lock:
            return self._lib.board_output(name.encode())

    def encode(self, message, values):
        data = ctypes.create_string_buffer(MOST)
        array = (ctypes.c_double * len(values))(*values)
        length = self._lib.board_encode(message.encode(), array, data)
        return None if length < 0 else data.raw[:length]

    def decode(self, message, data, count):
        values = (ctypes.c_double * max(count, 1))()
        if self._lib.board_decode(message.encode(), bytes(data), len(data), values) != 0:
            return None
        return list(values)[:count]
