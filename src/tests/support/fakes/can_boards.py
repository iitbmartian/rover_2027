"""Fake boards on a CAN bus, written with the standard library, and what the tests share."""

import os
import socket
import struct
import threading
import time
from pathlib import Path

import pytest
from configs_values import CONFIG, safe_frames
from rover_test_utils import wait_for

CHANNEL = "vcan0"
NO_CHANNEL = "nocan9"  # an interface that does not exist
FRAME = struct.Struct("=IB3x8s")  # struct can_frame
FLAGS = 0xE0000000  # extended, remote and error frames
SHIFT = CONFIG.id_shift


def on_every_bus(channel=CHANNEL):
    """The channel argument of can.launch.py that puts every bus with boards on one interface."""
    return ",".join(f"{b.name}={channel}" for b in CONFIG.buses if CONFIG.nodes_on(b.name))


def can_id(node, kind):
    return node << SHIFT | kind


# what configs/can/boards.yaml says is safe: id -> bytes
SAFE_AT_START = safe_frames()
WHEEL_SAFE = {i: d for i, d in SAFE_AT_START.items() if i >> SHIFT <= 4}
NOT_AT_START = tuple(safe_frames(at_start=False))  # input_vel of the two ODrives


def have_bus():
    try:
        with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as s:
            s.bind((CHANNEL,))
        return Path(f"/sys/class/net/{CHANNEL}/operstate").read_text().strip() != "down"
    except (AttributeError, OSError):
        return False


def require_bus():
    """Skip a bus test where there is no vcan0.

    With BUS_TESTS_REQUIRED=1 that is a failure, so a machine that has the bus cannot skip them.
    """
    if not have_bus():
        message = f"no {CHANNEL} interface"
        if os.environ.get("BUS_TESTS_REQUIRED") == "1":
            pytest.fail(f"{message}, and BUS_TESTS_REQUIRED=1")
        pytest.skip(message)


class Boards:
    """Every board of the bus at once: records what is on it and sends frames."""

    def __init__(self):
        self.sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 22)
        self.sock.bind((CHANNEL,))
        self.sock.settimeout(0.05)
        self.rows = []  # (time.monotonic(), id, data)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._read, daemon=True)
        self._thread.start()

    def _read(self):
        while not self._stop.is_set():
            try:
                raw = self.sock.recv(FRAME.size)
            except TimeoutError:
                continue
            ident, length, data = FRAME.unpack(raw)
            if not ident & FLAGS:
                self.rows.append((time.monotonic(), ident, data[:length]))

    def send(self, ident, data=b""):
        raw = FRAME.pack(ident, len(data), bytes(data).ljust(8, b"\0"))
        end = time.monotonic() + 2.0
        while True:
            try:
                self.sock.send(raw)
                return
            except OSError:  # ENOBUFS: the send queue is full for a moment
                if time.monotonic() > end:
                    raise
                time.sleep(0.001)

    def frames(self, ident, since=0.0):
        return [(t, d) for t, i, d in list(self.rows) if i == ident and t >= since]

    def wait_for_frame(self, ident, data, since=0.0, timeout=5.0):
        """The time the first such frame was seen."""

        def seen():
            return [t for t, d in self.frames(ident, since) if d == data]

        return wait_for(seen, timeout, f"frame {ident:#05x} {data.hex()} on {CHANNEL}")[0]

    def close(self):
        self._stop.set()
        self._thread.join(timeout=2)
        self.sock.close()


def says_disconnected(status):
    text = " ".join([status.message, *(v.value for v in status.values)]).lower()
    flag = any(
        v.key.lower() in ("connected", "link.connected") and v.value.lower() in ("false", "no", "0")
        for v in status.values
    )
    return flag or "disconnected" in text
