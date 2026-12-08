"""What the wheel boards send, as the tests of both packages build it."""

import struct

from configs_values import kind, node_id
from rover_msgs.msg import CanFrame

NODES = {wheel: node_id(wheel) for wheel in ("fr", "fl", "br", "bl")}
MOTOR, SENSOR, HEARTBEAT, CHECK, REPLY, STEER, DRIVE, LIMIT = (
    kind("wheel_legacy", name)
    for name in (
        "motor",
        "sensor",
        "heartbeat",
        "sensor_check",
        "heartbeat_reply",
        "steer_pwm",
        "drive_pwm",
        "limit",
    )
)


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
