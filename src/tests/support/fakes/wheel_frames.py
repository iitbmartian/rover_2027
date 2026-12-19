"""What the wheel boards send, packed with literal formats: a check of configs/ of its own."""

import struct

from configs_values import kind, node_id
from rover_msgs.msg import CanFrame

NODES = {wheel: node_id(wheel) for wheel in ("fr", "fl", "br", "bl")}
HEARTBEAT, REPLY, MOTORS = (
    kind("wheel", name) for name in ("heartbeat", "heartbeat_reply", "motors")
)


def frame(kind, data, node=1, stamp=(0, 0)):
    msg = CanFrame(node_id=node, type=kind, length=len(data))
    msg.data = list(bytes(data).ljust(8, b"\0"))
    msg.header.stamp.sec, msg.header.stamp.nanosec = stamp
    return msg


def reply(total, state=0, version=2, config_hash=0, sequence=0, overflows=0):
    return struct.pack("<HBBHBB", total, state, version, config_hash, sequence, overflows)


def motors(drive=0, steer=0, sequence=0):
    """Raw duty, -1000 to 1000."""
    return struct.pack("<hhB", drive, steer, sequence)
