#!/usr/bin/env python3
"""Run one wheel board's two motors straight over CAN, with no ROS node in between.

python3 can_wheel_gui.py fr [--bus can0] [--max-duty 0.5]

Stop the ROS stack first (rover stack stop): its board node sends the same motors frame, and the
window refuses to drive while it sees another sender. Duties are raw, as the board takes them: no
directions.yaml sign, no deadband, no brake. A motor runs only while its button is held, for at most
MAX_PRESS seconds; otherwise the safe frame (both motors 0) goes out. The board stops both motors
200 ms after the last frame, and holds the steering at its +-130 deg software limit.
"""

import argparse
import math
import random
import socket
import struct
import time
import tkinter as tk

NODES = {"fr": 1, "fl": 2, "br": 3, "bl": 4}  # configs/can: node ids of the wheel boards
# frame types, configs/can/boards.yaml (class wheel)
HEARTBEAT, SENSORS, REPLY, MOTORS, LIMIT = 2, 4, 6, 9, 10
RAW_MAX = 1000  # motors_raw_max: raw duty of full duty
INVALID = -32768
SEND_PERIOD = 0.02  # s between motors frames
HEARTBEAT_PERIOD = 0.1  # s
MAX_PRESS = 3.0  # s, a held button stops after this
OTHER_SENDER_HOLD = 1.0  # s after another sender's frame before this window drives again
STATE_BITS = (
    "restarted",
    "limit left",
    "limit right",
    "steer cut",
    "filter fault",
    "motors timed out",
)
BUTTONS = (
    ("Drive +", 1, 0),
    ("Drive -", -1, 0),
    ("Steer + (left)", 0, 1),
    ("Steer - (right)", 0, -1),
)


class CanWheel:
    """The CAN side: the frames of one wheel board."""

    def __init__(self, bus, node):
        self.node = node
        self.sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.sock.bind((bus,))
        self.sock.setblocking(False)
        self.sequence = 0
        self.request_sum = None
        self.sensors = None
        self.reply = None
        self.reply_age = math.inf
        self.limit = None
        self.other_sender_at = -math.inf

    def ident(self, kind):
        return (self.node << 5) | kind

    def _send(self, kind, data):
        self.sock.send(struct.pack("=IB3x8s", self.ident(kind), len(data), data.ljust(8, b"\0")))

    def motors(self, drive, steer):
        """Raw duties from -RAW_MAX to RAW_MAX; both zero sends the safe frame."""
        if drive == 0 and steer == 0:
            self._send(MOTORS, bytes(5))
            return
        self.sequence = self.sequence % 255 + 1  # 1 to 255, 0 is the safe frame
        self._send(MOTORS, struct.pack("<hhB", drive, steer, self.sequence))

    def heartbeat(self):
        first, second = random.randint(0, 252), random.randint(0, 252)
        self.request_sum = first + second
        self._send(HEARTBEAT, bytes((first, second)))

    def read(self, now):
        """Every waiting frame: the board's are kept, ours sent by another program are noted."""
        while True:
            try:
                frame = self.sock.recv(16)
            except BlockingIOError:
                return
            ident, length, data = struct.unpack("=IB3x8s", frame)
            ident &= socket.CAN_SFF_MASK
            if ident in (self.ident(MOTORS), self.ident(HEARTBEAT)):
                self.other_sender_at = now  # a raw socket does not get its own frames back
            elif ident == self.ident(SENSORS) and length == 8:
                self.sensors = struct.unpack("<hhhh", data)
            elif ident == self.ident(REPLY) and length == 8:
                total, state, version, config_hash, last_seq, _ = struct.unpack("<HBBHBB", data)
                if total == self.request_sum:
                    self.reply = (state, version, config_hash, last_seq)
                    self.reply_age = now
            elif ident == self.ident(LIMIT) and length >= 2:
                self.limit = (data[0], data[1])


class Window:
    def __init__(self, root, wheel, can, max_duty):
        self.root, self.can, self.max_duty = root, can, max_duty
        self.held = None  # (drive sign, steer sign, since)
        self.next_send = self.next_heartbeat = 0.0
        root.title(f"{wheel} over CAN")
        root.protocol("WM_DELETE_WINDOW", self.close)
        tk.Label(
            root, text=f"Wheel {wheel}: board node {can.node}, raw CAN", font=("", 13, "bold")
        ).pack(pady=4)
        self.banner = tk.Label(root, text="", fg="white", bg="#b3141f", font=("", 11, "bold"))
        self.banner.pack(fill="x")
        self.duty = tk.DoubleVar(value=min(0.2, max_duty))
        tk.Scale(
            root,
            from_=0.0,
            to=max_duty,
            resolution=0.01,
            orient="horizontal",
            length=320,
            label="Duty (0 to 1 of full)",
            variable=self.duty,
        ).pack(padx=8)
        pad = tk.Frame(root)
        pad.pack(pady=6)
        for i, (text, drive, steer) in enumerate(BUTTONS):
            button = tk.Button(pad, text=text, width=16, height=2)
            button.grid(row=i // 2, column=i % 2, padx=4, pady=4)
            button.bind("<ButtonPress-1>", lambda _e, d=drive, s=steer: self.press(d, s))
            button.bind("<ButtonRelease-1>", lambda _e: self.release())
            button.bind("<Leave>", lambda _e: self.release())
        tk.Button(root, text="STOP", bg="#b3141f", fg="white", width=34, command=self.release).pack(
            pady=4
        )
        self.status = tk.Label(root, text="", justify="left", font=("monospace", 10), anchor="w")
        self.status.pack(fill="x", padx=8, pady=6)
        root.bind("<FocusOut>", lambda _e: self.release())
        self.tick()

    def press(self, drive, steer):
        self.held = (drive, steer, time.monotonic())

    def release(self):
        self.held = None

    def command(self, now):
        """The raw duties to send now."""
        if self.held is None or now - self.can.other_sender_at < OTHER_SENDER_HOLD:
            return 0, 0
        drive, steer, since = self.held
        if now - since > MAX_PRESS:
            self.held = None
            return 0, 0
        raw = round(self.duty.get() * RAW_MAX)
        return drive * raw, steer * raw

    def tick(self):
        now = time.monotonic()
        self.can.read(now)
        drive, steer = self.command(now)
        if now >= self.next_send:
            self.can.motors(drive, steer)
            self.next_send = now + SEND_PERIOD
        if now >= self.next_heartbeat:
            self.can.heartbeat()
            self.next_heartbeat = now + HEARTBEAT_PERIOD
        self.show(now, drive, steer)
        self.root.after(5, self.tick)

    def show(self, now, drive, steer):
        other = now - self.can.other_sender_at < OTHER_SENDER_HOLD
        self.banner.config(
            text="Another program drives this board: rover stack stop" if other else ""
        )
        lines = [f"sending   drive {drive / RAW_MAX:+.2f}  steer {steer / RAW_MAX:+.2f}"]
        sensors = self.can.sensors
        if sensors:
            drive_a, steer_a, velocity, angle = sensors
            value = lambda raw, scale, fmt: "n/a" if raw == INVALID else format(raw * scale, fmt)  # noqa: E731
            lines += [
                f"steer     {value(angle, 0.0001 * 180 / math.pi, '+7.1f')} deg",
                f"drive     {value(velocity, 0.001, '+7.3f')} rad/s",
                f"current   drive {value(drive_a, 0.01, '.2f')} A"
                f"  steer {value(steer_a, 0.01, '.2f')} A",
            ]
        else:
            lines.append("no sensor frame yet")
        if self.can.reply and now - self.can.reply_age < 0.5:
            state, version, config_hash, last_seq = self.can.reply
            bits = ", ".join(n for i, n in enumerate(STATE_BITS) if state >> i & 1) or "none"
            lines += [
                f"heartbeat ok  hash 0x{config_hash:04x}  protocol {version}  last seq {last_seq}",
                f"state     {bits}",
            ]
        else:
            lines.append("heartbeat: no reply")
        if self.can.limit:
            lines.append(f"limits    left {self.can.limit[0]}  right {self.can.limit[1]}")
        self.status.config(text="\n".join(lines))

    def close(self):
        for _ in range(3):
            self.can.motors(0, 0)
        self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("wheel", nargs="?", default="fr", choices=sorted(NODES))
    parser.add_argument("--bus", default="can0")
    parser.add_argument("--max-duty", type=float, default=0.5, help="slider top, at most 0.9")
    args = parser.parse_args()
    can = CanWheel(args.bus, NODES[args.wheel])
    root = tk.Tk()
    Window(root, args.wheel, can, min(max(args.max_duty, 0.05), 0.9))
    try:
        root.mainloop()
    finally:
        for _ in range(3):
            can.motors(0, 0)


if __name__ == "__main__":
    main()
