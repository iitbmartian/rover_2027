"""Build and read sensor_msgs/JointState."""

import math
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
    def usable(pos, vel, names):
        """The joints that may count as fresh: a steering joint needs a usable angle, a drive joint
        a usable speed. A value that was left out never counts."""
        return [n for n in names if (n in pos if n.endswith("_steer") else n in vel)]

    @staticmethod
    def mirror(stamp, names, pos, drive_pos, vel):
        """The joints of the drive: a steering joint's position is its angle, a drive joint's the
        accumulated wheel angle. A value that is unknown is NaN."""
        angles = [(pos if n.endswith("_steer") else drive_pos).get(n, math.nan) for n in names]
        speeds = [vel.get(n, math.nan) for n in names]
        return JointStateMsg.make(stamp, names, position=angles, velocity=speeds)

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
