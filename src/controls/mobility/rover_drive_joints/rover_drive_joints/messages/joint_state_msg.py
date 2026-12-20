"""Build and read sensor_msgs/JointState."""

import math

from sensor_msgs.msg import JointState


class JointStateMsg:
    """JointState to and from dicts by joint name. Holds no state.

    Example:
        msg = JointStateMsg.make(stamp, ["fl_drive"], velocity=[1.0])
        positions, velocities, efforts = JointStateMsg.to_dicts(msg)
    """

    @staticmethod
    def to_dicts(msg):
        """(positions, velocities, efforts) by joint name, as the message gives them. A value that
        is missing or not finite is left out; there is no other judgement of a value."""
        pos, vel, eff = {}, {}, {}
        fields = ((msg.position, pos), (msg.velocity, vel), (msg.effort, eff))
        for i, name in enumerate(msg.name):
            for values, out in fields:
                if i < len(values) and math.isfinite(values[i]):
                    out[name] = values[i]
        return pos, vel, eff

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
