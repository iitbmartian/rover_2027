"""Build and read rover_msgs/WheelFeedback.

A value that is not finite, or beyond any plausible one (RoverValues.plausible_limits), is dropped.
"""

import math

from rover_msgs.msg import WheelFeedback, WheelModuleState
from rover_node_kit.values.rover_values import RoverValues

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


class WheelFeedbackMsg:
    """WheelFeedback to and from dicts. Holds no state.

    Example:
        msg = WheelFeedbackMsg.make(stamp, source, seq, [{"wheel": "fl", "flags": 0}])
        positions, velocities, fresh = WheelFeedbackMsg.to_dicts(msg)
    """

    @staticmethod
    def make(stamp, source, seq, modules, frame_id="base_link"):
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

    @staticmethod
    def usable(pos, vel, names):
        """The joints that may count as fresh: a steering joint needs a usable angle, a drive joint
        a usable speed. A value that was left out never counts."""
        return [n for n in names if (n in pos if n.endswith("_steer") else n in vel)]

    @staticmethod
    def to_dicts(msg):
        """(positions, velocities, fresh joints) of the modules flagged valid."""
        limits = RoverValues.plausible_limits()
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
        return pos, vel, WheelFeedbackMsg.usable(pos, vel, present)
