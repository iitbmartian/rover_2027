"""A source JointState into the feedback state of a node."""

import math


class JointIngest:
    """Maps one message into node.pos, vel, drive_pos and src_time, dropping implausible values.

    Example:
        JointIngest(node).take("joint_states", msg)
    """

    def __init__(self, node):
        self._node = node

    def take(self, topic, msg):
        """Store what msg, received on topic, says about the mapped joints."""
        node = self._node
        index = {n: i for i, n in enumerate(msg.name)}
        now = node.get_clock().now()
        got = []
        for m in node.maps.values():
            if m.topic != topic or m.name not in index:
                continue
            i = index[m.name]
            if m.is_steer:
                main = (node.pos, m.joint, getattr(msg, m.field), i, m.value, node.max_angle)
            else:
                main = (node.vel, m.joint, getattr(msg, m.field), i, m.rate, node.max_speed)
            if self._store(*main):
                node.src_time[m.joint] = now
                got.append(m.joint)
                # the second value of the joint counts only with a main one that was taken
                if not m.is_steer and m.field == "velocity":
                    self._store(node.drive_pos, m.joint, msg.position, i, m.rate, node.max_angle)
                if m.is_steer and m.field == "position":
                    self._store(node.vel, m.joint, msg.velocity, i, m.rate, node.max_speed)
        node.mark_new(got)

    def _store(self, out, joint, values, i, convert, limit):
        """Store the mapped value, unless it is missing, not finite or implausible."""
        if i >= len(values):
            return False
        value = convert(values[i])
        if not abs(value) <= limit:  # also NaN
            if not math.isnan(value):
                self._node.get_logger().warn(
                    f"{joint}: implausible source value {value:g} dropped",
                    throttle_duration_sec=5.0,
                )
            return False
        out[joint] = value
        return True
