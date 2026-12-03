"""What the wheel tests share: the actuator node's files, commands and fake heartbeat answers. The
frames the boards send are in the tests of rover_sensors."""

import struct
import sys
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rover_msgs.msg import DriveCommand

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "rover_sensors"))
from wheel_frames import (  # noqa: E402, F401
    CHECK,
    DRIVE,
    HEARTBEAT,
    LIMIT,
    MOTOR,
    NODES,
    REPLY,
    SENSOR,
    STEER,
    frame,
    motor,
    sensor,
    sensor_check,
)

SHARE = Path(get_package_share_directory("rover_actuators"))
CONFIG = SHARE / "config" / "wheels.yaml"


def argv(**params):
    executable = Path(get_package_prefix("rover_actuators")) / "lib" / "rover_actuators"
    out = [str(executable / "wheel_actuator_node"), "--ros-args", "--params-file", str(CONFIG)]
    for name, value in params.items():
        out += ["-p", f"{name}:={value}"]
    return out


def command(drive=(10, 20, 30, 40), steer=(50, 60, 70, 80)):
    return DriveCommand(
        drive_direction=[True, False, True, False, False][: len(drive)],
        drive_pwm=list(drive),
        explicit_direction=[False, True, False, True],
        explicit_pwm=list(steer),
    )


def answer(data):
    """The bytes a healthy board returns for a heartbeat."""
    return struct.pack("<H", int(data[0]) + int(data[1]))  # data is a uint8 array
