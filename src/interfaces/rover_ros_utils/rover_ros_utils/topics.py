"""Names, QoS and JointState helpers of the drive stack. Names are relative, remap to move them."""

import sys

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState

from rover_ros_utils.rover_config import plausible_limits
from rover_ros_utils.wheels import WHEELS

CMD_VEL = "cmd_vel"
STEER_MODE = "mobility/steer_mode"
STEER_AIM = "mobility/steer_aim"
SETPOINTS = "mobility/wheel_setpoints"
JOINT_STATES = "mobility/joint_states"  # the plain mirror of WHEEL_FEEDBACK
WHEEL_FEEDBACK = "mobility/wheel_feedback"
EFFORT_CMD = "mobility/effort_cmd"
ESTOP = "mobility/estop"
ARM_SRV = "mobility/arm"
WHEEL_ODOM = "mobility/wheel_odom"
DIAGNOSTICS = "mobility/diagnostics"

STEER_JOINTS = tuple(f"{w}_steer" for w in WHEELS)
DRIVE_JOINTS = tuple(f"{w}_drive" for w in WHEELS)
JOINTS = STEER_JOINTS + DRIVE_JOINTS

# State like topics are published latched (rover_ros_utils.qos.LATCHED). This reads them from any
# publisher, latched or not, such as `ros2 topic pub`.
STATE_SUB = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE
)


def joint_state_to_dicts(msg):
    """(positions, velocities, efforts) by joint name, leaving out missing and non finite values,
    and angles and speeds beyond any plausible one (rover_config.plausible_limits)."""
    limits = plausible_limits()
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


def make_joint_state(stamp, names, position=None, velocity=None, effort=None):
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
