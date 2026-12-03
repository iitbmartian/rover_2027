"""rover_msgs/WheelFeedback and its JointState mirror.

A value that is not finite, or beyond any plausible one (rover_config.plausible_limits), is dropped.
"""

import math

from rover_msgs.msg import WheelFeedback, WheelModuleState
from sensor_msgs.msg import JointState

from rover_ros_utils.params import param
from rover_ros_utils.rover_config import plausible_limits
from rover_ros_utils.topics import JOINT_STATES, WHEEL_FEEDBACK, joint_state_to_dicts

_FLOATS = (
    "steer_position",
    "steer_velocity",
    "drive_position",
    "drive_velocity",
    "steer_position_variance",
    "drive_velocity_variance",
    "steer_effort",
    "drive_effort",
    "steer_current",
    "drive_current",
)


def make_wheel_feedback(stamp, source, seq, modules, frame_id="base_link"):
    """modules: dicts keyed by WheelModuleState fields. A missing float becomes NaN."""
    msg = WheelFeedback()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.source = int(source)
    msg.seq = int(seq) & 0xFFFFFFFF
    for values in modules:
        module = WheelModuleState()
        module.wheel = str(values["wheel"])
        module.sample_time = values.get("sample_time") or stamp
        module.seq = int(values.get("seq", 0)) & 0xFFFFFFFF
        for name in _FLOATS:
            value = values.get(name)
            setattr(module, name, math.nan if value is None else float(value))
        module.flags = int(values.get("flags", 0)) & 0xFFFF
        msg.modules.append(module)
    return msg


def _usable(pos, vel, names):
    """The joints that may count as fresh: a steering joint needs a usable angle, a drive joint a
    usable speed. A value that was left out never counts."""
    return [n for n in names if (n in pos if n.endswith("_steer") else n in vel)]


def wheel_feedback_to_dicts(msg):
    """(positions, velocities, fresh joints) of the modules flagged valid."""
    limits = plausible_limits()
    angle, speed = limits["max_joint_angle"], limits["max_joint_speed"]
    pos, vel, present = {}, {}, []
    for m in msg.modules:
        steer, drive = f"{m.wheel}_steer", f"{m.wheel}_drive"
        if m.flags & WheelModuleState.STEER_VALID:
            present.append(steer)
            if abs(m.steer_position) <= angle:  # false for NaN
                pos[steer] = m.steer_position
            if abs(m.steer_velocity) <= speed:
                vel[steer] = m.steer_velocity
        if m.flags & WheelModuleState.DRIVE_VALID:
            present.append(drive)
            if abs(m.drive_velocity) <= speed:
                vel[drive] = m.drive_velocity
    return pos, vel, _usable(pos, vel, present)


def subscribe_feedback(node, callback, qos=10):
    """callback(pos, vel, fresh, stamp). Parameter feedback_msg picks wheel_feedback or the
    joint_states mirror."""
    kind = str(param(node, "feedback_msg", "wheel_feedback")).strip().lower()
    if kind == "joint_states":

        def on_joint_state(msg):
            pos, vel, _ = joint_state_to_dicts(msg)
            callback(pos, vel, _usable(pos, vel, msg.name), msg.header.stamp)

        return node.create_subscription(JointState, JOINT_STATES, on_joint_state, qos)
    if kind != "wheel_feedback":
        raise ValueError(f"feedback_msg must be wheel_feedback or joint_states, got {kind!r}")

    def on_feedback(msg):
        pos, vel, present = wheel_feedback_to_dicts(msg)
        callback(pos, vel, present, msg.header.stamp)

    return node.create_subscription(WheelFeedback, WHEEL_FEEDBACK, on_feedback, qos)
