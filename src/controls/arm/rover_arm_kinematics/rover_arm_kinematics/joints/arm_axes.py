"""The axes an operator moves on the arm, in the field order of rover_msgs/ArmJog. No ROS."""

from dataclasses import dataclass


@dataclass(frozen=True)
class ArmAxis:
    """One arm axis and the parameter of its top value.

    Example:
        >>> ArmAxis("elbow", "top_elbow").top
        'top_elbow'
    """

    name: str  # the field of rover_msgs/ArmJog
    top: str  # the parameter in configs/arm/limits.yaml: what a full deflection means


AXES = (
    ArmAxis("base", "top_base"),
    ArmAxis("shoulder", "top_shoulder"),
    ArmAxis("elbow", "top_elbow"),
    ArmAxis("wrist_pitch", "top_wrist_pitch"),
    ArmAxis("wrist_roll", "top_wrist_roll"),
    ArmAxis("gripper", "top_gripper"),
    ArmAxis("gripper_servo", "top_gripper_servo"),  # how fast the servo moves
)
