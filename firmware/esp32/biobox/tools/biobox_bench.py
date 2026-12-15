#!/usr/bin/env python3
"""Bench tool for one BIOBOX board, without ROS (Python 3, PyYAML).

    python biobox_bench.py 192.168.0.69 feed --save-dir frames | state | set --led 1 | peltier

Ports, packet types and byte layouts come from configs/bio/biobox.yaml. `peltier` repeats the
command every quarter of the timeout and switches the Peltier off at the end. Fit a heatsink and fan
first.
"""

import argparse
import socket
import struct
import time
from pathlib import Path

import yaml

LAYOUTS = Path(__file__).resolve().parents[4] / "configs" / "bio" / "biobox.yaml"
CONNECT_TIMEOUT_S = 3.0
READ_TIMEOUT_S = 2.0
PELTIER_LIMIT_S = 120.0  # the longest `peltier` run


class Layouts:
    """The ROS layouts of configs/bio/biobox.yaml."""

    def __init__(self, path=LAYOUTS):
        self.values = yaml.safe_load(path.read_text(encoding="utf-8"))["biobox"]["ros__parameters"]

    def packet(self, message, **fields):
        layout = self.values[message]
        data = bytearray(layout["length"])
        for name, value in fields.items():
            data[layout[name]["offset"]] = value
        return bytes([layout["type"], layout["length"], *data])

    def state(self, data):
        layout = self.values["state"]
        return {k: data[v["offset"]] for k, v in layout.items() if isinstance(v, dict)}


class Connection:
    def __init__(self, host, port):
        self.sock = socket.create_connection((host, port), timeout=CONNECT_TIMEOUT_S)
        self.sock.settimeout(READ_TIMEOUT_S)

    def read(self, count):
        data = bytearray()
        while len(data) < count:
            chunk = self.sock.recv(count - len(data))
            if not chunk:
                raise ConnectionError("the board closed the socket")
            data += chunk
        return bytes(data)

    def close(self):
        self.sock.close()


class Feed:
    def __init__(self, layouts, host):
        self.feed = layouts.values["feed"]
        self.link = Connection(host, layouts.values["feed_port"])

    def frame(self):
        header = self.link.read(self.feed["header_bytes"])
        if header[0] != self.feed["type"]:
            raise ValueError(f"packet type {header[0]} on the feed")
        numbers = {
            n: struct.unpack_from("<I", header, self.feed[n]["offset"])[0]
            for n in ("capture_ms", "sequence", "jpeg_length")
        }
        return numbers, self.link.read(numbers["jpeg_length"])


class Control:
    def __init__(self, layouts, host):
        self.layouts = layouts
        self.link = Connection(host, layouts.values["control_port"])

    def send(self, message, **fields):
        self.link.sock.sendall(self.layouts.packet(message, **fields))

    def next_state(self, token=None):
        """The next state the board sends, or the one that answers `token`."""
        state_type = self.layouts.values["state"]["type"]
        while True:
            kind, length = self.link.read(2)
            data = self.link.read(length)
            state = self.layouts.state(data) if kind == state_type else None
            if state and token in (None, state["token"]):
                return state


def run_feed(layouts, args):
    feed = Feed(layouts, args.host)
    start = time.monotonic()
    count = 0
    while args.frames == 0 or count < args.frames:
        numbers, jpeg = feed.frame()
        count += 1
        rate = count / max(time.monotonic() - start, 1e-9)
        print(
            f"frame {numbers['sequence']} at {numbers['capture_ms']} ms, {len(jpeg)} bytes, "
            f"{rate:.1f} Hz"
        )
        if args.save_dir:
            Path(args.save_dir).mkdir(parents=True, exist_ok=True)
            name = f"{numbers['sequence']:06d}_{numbers['capture_ms']}.jpg"
            (Path(args.save_dir) / name).write_bytes(jpeg)


def run_state(layouts, args):
    control = Control(layouts, args.host)
    control.send("state_request", token=1)
    print(control.next_state(token=1))


def run_set(layouts, args):
    control = Control(layouts, args.host)
    control.send("relay_command", led=args.led, peltier=args.peltier)
    control.send("state_request", token=1)
    print(control.next_state(token=1))


def run_peltier(layouts, args):
    seconds = min(args.seconds, PELTIER_LIMIT_S)
    control = Control(layouts, args.host)
    period = layouts.values["command_timeout"] / 4
    end = time.monotonic() + seconds
    try:
        while time.monotonic() < end:
            control.send("relay_command", led=args.led, peltier=1)
            print(f"peltier on, {end - time.monotonic():.0f} s left")
            time.sleep(min(period, max(end - time.monotonic(), 0)))
    finally:
        control.send("relay_command", led=args.led, peltier=0)
        print("peltier off")


def parser():
    top = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    top.add_argument("host", help="IP of the board, 192.168.0.(68 + BOX_ID) by default")
    sub = top.add_subparsers(dest="command", required=True)
    feed = sub.add_parser("feed", help="read frames")
    feed.add_argument("--frames", type=int, default=0, help="stop after this many (0: no end)")
    feed.add_argument("--save-dir", help="write each JPEG here")
    feed.set_defaults(run=run_feed)
    sub.add_parser("state", help="print the outputs").set_defaults(run=run_state)
    state = sub.add_parser("set", help="set the outputs, then print them")
    state.add_argument("--led", type=int, choices=(0, 1), default=0)
    state.add_argument("--peltier", type=int, choices=(0, 1), default=0)
    state.set_defaults(run=run_set)
    peltier = sub.add_parser("peltier", help="Peltier on for a while, then off")
    peltier.add_argument("--seconds", type=float, default=30.0, help=f"up to {PELTIER_LIMIT_S:.0f}")
    peltier.add_argument("--led", type=int, choices=(0, 1), default=0)
    peltier.set_defaults(run=run_peltier)
    return top


def main():
    args = parser().parse_args()
    try:
        args.run(Layouts(), args)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
