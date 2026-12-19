"""The CanFrame of the board case books: a frame as the driver publishes it on can/<board>/rx.

Example:
    side.feed.publish(can_frame(node_id, 1, bytes(6), stamp=(7, 0)))
"""

from rover_msgs.msg import CanFrame


def can_frame(node_id, kind, data, stamp=(0, 0)):
    """A CanFrame as the driver publishes it on can/<board>/rx."""
    msg = CanFrame(node_id=node_id, type=kind, length=len(data))
    msg.data = list(bytes(data).ljust(8, b"\0"))
    msg.header.stamp.sec, msg.header.stamp.nanosec = stamp
    return msg
