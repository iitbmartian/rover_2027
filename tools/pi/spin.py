#!/usr/bin/env python3
"""Turn one drive motor at a low duty for a short time, straight over CAN, past the drive controller.

python3 spin.py fr          # forward, 30 % duty, 2 s
python3 spin.py br -300     # backward
Wheels off the ground. Ctrl+C stops; the board also stops 200 ms after the last frame.
Stop the ROS stack first (bash ~/rover.sh stop): its zero frames would fight this.
"""
import socket
import struct
import sys
import time

NODES = {"fr": 1, "fl": 2, "br": 3, "bl": 4}
MAX_DUTY = 400  # of 1000
SECONDS = 2.0
MOTORS_TYPE = 9


def main():
    wheel = sys.argv[1] if len(sys.argv) > 1 else ""
    duty = int(sys.argv[2]) if len(sys.argv) > 2 else 300
    if wheel not in NODES or abs(duty) > MAX_DUTY:
        sys.exit(f"use: spin.py fr|fl|br|bl [duty, -{MAX_DUTY}..{MAX_DUTY}]")
    bus = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    bus.bind(("can0",))

    def send(drive, sequence):
        data = struct.pack("<hhB", drive, 0, sequence)  # steering always 0
        can_id = NODES[wheel] << 5 | MOTORS_TYPE
        bus.send(struct.pack("=IB3x8s", can_id, len(data), data.ljust(8, b"\0")))

    print(f"{wheel}: drive {duty}/1000 for {SECONDS:g} s")
    try:
        end, sequence = time.monotonic() + SECONDS, 0
        while time.monotonic() < end:
            sequence = sequence % 255 + 1
            send(duty, sequence)
            time.sleep(0.02)
    finally:
        send(0, 0)
        print("stopped")


if __name__ == "__main__":
    main()
