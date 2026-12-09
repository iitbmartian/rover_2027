"""A small repository with one firmware board, for the tests of the firmware framework."""

from tree import write

BOARD = "firmware/stm32/lamp"
SUITE = "src/tests/ros2/firmware/lamp"
MANIFEST = """
board: lamp
link: can
header: config.h
sources: [logic.c]
build: [make]
driver: [src/hardware/lamp_driver]
settings:
  NODE_ID: {value: 12, ros: {file: src/hardware/can_bus/config/bus.yaml, key: bus.node_id}}
  COMMAND_TIMEOUT_MS:
    value: 200
    ros: {file: src/hardware/can_bus/config/bus.yaml, key: bus.timeout, factor: 1000}
  DRIVE_TYPE: {value: 18}
  DRIVE_LENGTH: {value: 2}
  DRIVE_SPEED_SCALE: {value: 0.5}
messages:
  drive: {to: board, file: src/hardware/can_bus/config/bus.yaml, key: bus.drive}
"""
HEADER = """
#pragma once
#define NODE_ID 12u
#define COMMAND_TIMEOUT_MS (200)  // ms
#define DRIVE_TYPE 0x12
#define DRIVE_LENGTH 2
#define DRIVE_SPEED_SCALE 0.5f
"""
ROS = """
bus:
  node_id: 12
  timeout: 0.2
  drive: {type: 18, length: 2, speed: {offset: 0, type: int16, scale: 0.5}}
"""
TEST = "import pytest\npytestmark = pytest.mark.ros\n"


def board_repo(root, changes=None):
    files = {
        f"{BOARD}/board.yaml": MANIFEST,
        f"{BOARD}/config.h": HEADER,
        f"{BOARD}/logic.c": '#include "config.h"\n',
        f"{SUITE}/host.cpp": "",
        "src/hardware/can_bus/config/bus.yaml": ROS,
        **{f"{SUITE}/test_{n}.py": TEST for n in ("settings", "frames", "talk", "build")},
        **(changes or {}),
    }
    return write(root, {name: text for name, text in files.items() if text is not None})
