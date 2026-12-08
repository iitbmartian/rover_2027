"""The values of one wheel module of a wheel feedback message."""

import math

from rover_msgs.msg import WheelModuleState


class ModuleState:
    """Collects a wheel's flags and values from the feedback state of a node.

    Example:
        modules = [ModuleState(node).of(wheel, present, stamp) for wheel in WHEELS]
    """

    def __init__(self, node):
        self._node = node

    def of(self, wheel, present, stamp):
        """Dict keyed by WheelModuleState fields. present: the joints being published."""
        node = self._node
        steer, drive = f"{wheel}_steer", f"{wheel}_drive"
        more_flags, more = node.module_extra(wheel)
        flags = self._flags(wheel, present) | more_flags
        times = [node.src_time[j] for j in (steer, drive) if j in node.src_time and j in present]

        def of(values, joint):
            return values.get(joint, math.nan) if joint in present else math.nan

        return {
            "wheel": wheel,
            "sample_time": max(times, key=lambda t: t.nanoseconds).to_msg() if times else stamp,
            "seq": node.mod_seq[wheel],
            "flags": flags,
            "steer_position": of(node.pos, steer),
            "steer_velocity": of(node.vel, steer),
            "drive_position": of(node.drive_pos, drive),
            "drive_velocity": of(node.vel, drive),
            "steer_position_variance": node.var.get(steer),
            "drive_velocity_variance": node.var.get(drive),
            "steer_effort": node.applied.get(steer),
            "drive_effort": node.applied.get(drive),
            **more,
        }

    def _flags(self, wheel, present):
        node = self._node
        flag = WheelModuleState
        steer, drive = f"{wheel}_steer", f"{wheel}_drive"
        flags = 0
        if steer in present:
            flags |= flag.STEER_VALID | (flag.STEER_NEW if steer in node.new_joints else 0)
        if drive in present:
            flags |= flag.DRIVE_VALID | (flag.DRIVE_NEW if drive in node.new_joints else 0)
        health = node.module_health(wheel)
        if health is not None:
            mag_ok, imu_ok, limit = health
            flags |= flag.HEALTH_REPORTED | (flag.MAG_OK if mag_ok else 0)
            flags |= (flag.IMU_OK if imu_ok else 0) | (flag.LIMIT_SWITCH if limit else 0)
        return flags
