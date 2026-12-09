"""How one joint of the target maps to the rover's joint."""


class JointMap:
    """One joint's source name, topic and conversion: value = sign * scale * raw + offset.

    Example:
        >>> JointMap("fl_steer", "FLE", "joint_states", sign=-1.0, offset=0.5).value(0.25)
        0.25
    """

    def __init__(self, joint, name, topic, sign=1.0, scale=1.0, offset=0.0, field=None):
        self.joint = joint
        self.is_steer = joint.endswith("_steer")
        self.name, self.topic = name, topic
        self.sign, self.scale, self.offset = float(sign), float(scale), float(offset)
        self.field = field or ("position" if self.is_steer else "velocity")

    def value(self, raw):
        """The mapped value. The offset applies to steering only."""
        return self.sign * self.scale * raw + (self.offset if self.is_steer else 0.0)

    def rate(self, raw):
        """The mapped rate or accumulated angle, without offset."""
        return self.sign * self.scale * raw
