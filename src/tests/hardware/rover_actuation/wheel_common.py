"""What the wheel tests share: the node's files, frames and fake heartbeat answers."""

import struct
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rover_msgs.msg import CanFrame, DriveCommand

SHARE = Path(get_package_share_directory("rover_actuation"))
CONFIG = SHARE / "config" / "wheels.yaml"
NODES = {"fr": 1, "fl": 2, "br": 3, "bl": 4}
MOTOR, SENSOR, HEARTBEAT, CHECK, REPLY, STEER, DRIVE, LIMIT = 0, 1, 2, 3, 6, 7, 8, 10


def argv(**params):
    executable = Path(get_package_prefix("rover_actuation")) / "lib" / "rover_actuation"
    out = [str(executable / "wheel_node"), "--ros-args", "--params-file", str(CONFIG)]
    for name, value in params.items():
        out += ["-p", f"{name}:={value}"]
    return out


def frame(kind, data, node=1, stamp=(0, 0)):
    msg = CanFrame(node_id=node, type=kind, length=len(data))
    msg.data = list(bytes(data).ljust(8, b"\0"))
    msg.header.stamp.sec, msg.header.stamp.nanosec = stamp
    return msg


def motor(steer_quad, drive_quad, steer_current=0, drive_current=0):
    return struct.pack("<hhhh", steer_quad, drive_quad, steer_current, drive_current)


def sensor(steer_mag, steer_rate):
    """The board's 4 byte sensor frame: AS5600 angle, then BNO055 gyro X."""
    return struct.pack("<Hh", steer_mag, steer_rate)


def sensor_check(as5600_status=0x20, bno_status=5, bno_ok=1, i2c_errors=0):
    """The board's reply to a sensor check request."""
    return bytes([as5600_status, bno_status, bno_ok, i2c_errors])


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
