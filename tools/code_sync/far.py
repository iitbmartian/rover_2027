#!/usr/bin/env python3
"""Runs on a rover computer, started over SSH by remote.py: an order as JSON in, an answer out."""

import json
import sys
from dataclasses import asdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from code_sync.device import Device, Order
from code_sync.primary import Primary, row_of


def main():
    asked = json.load(sys.stdin)
    device, order = Device(asked["name"], asked["checkout"]), Order(**asked["order"])
    if "copies" in asked:
        answer = Primary(device, asked["copies"]).deliver(order, asked["before"])
    else:
        answer = {"rows": [asdict(row_of(device.name, device.take, order))]}
    print(json.dumps(answer))


if __name__ == "__main__":
    main()
