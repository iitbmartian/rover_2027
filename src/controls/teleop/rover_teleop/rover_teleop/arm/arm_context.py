from rover_msgs.msg import ArmJog

from rover_teleop.mapping.teleop_context import TeleopContext

# the ArmJog fields that are no arm axis
NOT_AXES = ("header", "brake")


class ArmContext:
    """The arm, whose axes are the float fields of rover_msgs/ArmJog: teleop sends only intent.

    Top values, ramps, the wrist mix and the motor topics belong to rover_arm_control, and the
    speed scale belongs to the drive, so the context has an empty table of gains.

    Example:
        >>> ArmContext.AXES[:2]
        ('base', 'shoulder')
    """

    AXES = tuple(f for f in ArmJog.get_fields_and_field_types() if f not in NOT_AXES)

    @staticmethod
    def make():
        """The context as a TeleopContext with an empty table of gains."""
        return TeleopContext("arm", {})
