"""Build and read sensor_msgs/JointState."""

import sys

from rover_node_kit.values.rover_values import RoverValues
from sensor_msgs.msg import JointState


class JointStateMsg:
    """JointState to and from dicts by joint name. Holds no state.

    Example:
        msg = JointStateMsg.make(stamp, ["fl_drive"], velocity=[1.0])
        positions, velocities, efforts = JointStateMsg.to_dicts(msg)
    """

    @staticmethod
    def to_dicts(msg):
        """(positions, velocities, efforts) by joint name, leaving out missing and non finite
        values, and angles and speeds beyond any plausible one (RoverValues.plausible_limits)."""
        limits = RoverValues.plausible_limits()
        pos, vel, eff = {}, {}, {}
        fields = (
            (msg.position, pos, limits["max_joint_angle"]),
            (msg.velocity, vel, limits["max_joint_speed"]),
            (msg.effort, eff, sys.float_info.max),
        )
        for i, name in enumerate(msg.name):
            for values, out, limit in fields:
                if i < len(values) and abs(values[i]) <= limit:  # false for NaN
                    out[name] = values[i]
        return pos, vel, eff

    @staticmethod
    def make(stamp, names, position=None, velocity=None, effort=None):
        """A JointState. ValueError unless each given list has one value per name."""
        msg = JointState()
        msg.header.stamp = stamp
        msg.name = list(names)
        for field, values in (("position", position), ("velocity", velocity), ("effort", effort)):
            if values is None:
                continue
            if len(values) != len(msg.name):
                raise ValueError(f"{field} has {len(values)} values for {len(msg.name)} joints")
            setattr(msg, field, [float(v) for v in values])
        return msg
