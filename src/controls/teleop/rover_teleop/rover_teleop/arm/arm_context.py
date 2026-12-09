from rover_teleop.arm.arm_mixer import ArmJoint
from rover_teleop.mapping.teleop_context import Gain, TeleopContext


class ArmContext:
    """The arm: one jog output for each command field that rover_actuators takes.

    Wrist, link base and gripper commands are -1 to 1 of full PWM, and the shoulder and elbow
    ODrives take velocities in rad/s (rover_msgs/ArmCommand with pos_vel false). The wrist and the
    base each have two motors, driven one by one: how the two combine into a pitch or a roll is
    not defined anywhere yet. The gripper servo is a position in -1 to 1 of its range, which the
    operator moves.

    Example:
        >>> ArmContext.make().gains["shoulder"].limit
        'top_shoulder'
    """

    JOINTS = (
        ArmJoint("wrist_l", "wrist_topic", "vel_l"),
        ArmJoint("wrist_r", "wrist_topic", "vel_r"),
        ArmJoint("base_1", "base_topic", "velocity"),
        ArmJoint("base_2", "base_topic", "velocity_2"),
        ArmJoint("shoulder", "joint_topic", "vel1"),
        ArmJoint("elbow", "joint_topic", "vel2"),
        ArmJoint("gripper", "gripper_topic", "motor"),
        ArmJoint("gripper_servo", "gripper_topic", "servo", position=True),
    )

    @staticmethod
    def make():
        """The context as a TeleopContext, with the top value of each joint in `top_<joint>`."""
        gains = {joint.name: Gain(f"top_{joint.name}", scaled=True) for joint in ArmContext.JOINTS}
        return TeleopContext("arm", gains)
