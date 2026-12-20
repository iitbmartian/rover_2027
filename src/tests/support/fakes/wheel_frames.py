"""What the STM32 boards of the wheels send and read, packed with literal formats: a check of
configs/ of its own."""

import struct

from configs_values import kind, node_id
from rover_msgs.msg import CanFrame

NODES = {wheel: node_id(wheel) for wheel in ("fr", "fl", "br", "bl")}
MOTOR1_SENSORS, MOTOR2_SENSORS, HEARTBEAT, REPLY, MOTORS = (
    kind("stm32", name)
    for name in ("motor1_sensors", "motor2_sensors", "heartbeat", "heartbeat_reply", "motors")
)
MAGNET_UNKNOWN, RATE_UNKNOWN = 0xFFFF, -32768


def frame(kind, data, node=1, stamp=(0, 0)):
    msg = CanFrame(node_id=node, type=kind, length=len(data))
    msg.data = list(bytes(data).ljust(8, b"\0"))
    msg.header.stamp.sec, msg.header.stamp.nanosec = stamp
    return msg


def sensors(clock=0, limit1=False, limit2=False, current=0, encoder=0, magnet=0xFFFF, rate=-32768):
    """Raw values of one motor: clock 6 bits, the limit bits, ADC byte, 16 bit encoder, magnet,
    rate."""
    first = (clock & 0x3F) | (0x40 if limit1 else 0) | (0x80 if limit2 else 0)
    return struct.pack("<BBHHh", first, current, encoder, magnet, rate)


def reply(total, state=0, version=3, config_hash=0, sequence=0, overflows=0):
    return struct.pack("<HBBHBB", total, state, version, config_hash, sequence, overflows)


def motors(drive=0, steer=0, sequence=0):
    """Raw duty, -1000 to 1000: motor 2 (the drive) first, then motor 1 (the steering)."""
    return struct.pack("<hhB", drive, steer, sequence)
