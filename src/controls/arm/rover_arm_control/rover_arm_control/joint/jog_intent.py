"""The deflection of each arm axis out of a rover_msgs/ArmJog."""

from dataclasses import dataclass

from rover_arm_kinematics.joints.arm_axes import AXES


@dataclass(frozen=True)
class JogIntent:
    """What one arm/jog asks for: {axis: deflection} and the brake flag.

    Example:
        intent = JogIntent.of(ArmJog(base=1.0))
        intent.deflections["base"], intent.deflected, intent.brake  # 1.0, True, False
    """

    deflections: dict
    brake: bool = False

    @classmethod
    def of(cls, msg):
        """The intent of an ArmJog message, one float per field of AXES."""
        return cls({a.name: float(getattr(msg, a.name)) for a in AXES}, bool(msg.brake))

    @property
    def deflected(self):
        """Whether any axis is deflected."""
        return any(value != 0.0 for value in self.deflections.values())
