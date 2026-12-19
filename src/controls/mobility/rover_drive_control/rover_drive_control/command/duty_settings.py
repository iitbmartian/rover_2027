"""The command settings of a drive adapter, read from its parameters and checked."""

import math
from dataclasses import dataclass

from rover_drive_joints.joint_names import JOINTS
from rover_node_kit.node.parameters import NodeParameters


@dataclass(frozen=True)
class DutySettings:
    """Duty limit and gate shared by all joints.

    Example:
        settings = DutySettings.read(node, RequiredSettings(node, source).read)
        deadbands, cmd_signs = settings.per_joint(joints, default_signs)
    """

    max_duty: float  # largest duty the actuator may get, above 0, at most 1
    deadband: float  # effort needed to overcome static friction, for a joint without its own
    start_effort: float  # an effort turns the actuator on from here
    stop_effort: float  # and off below this

    @classmethod
    def read(cls, node, required):
        """Read and check. required(name) gives a value the settings file must hold."""
        max_duty = float(required("max_duty"))
        deadband = float(required("deadband"))
        NodeParameters.guard(
            node,
            ["max_duty", "deadband"],
            positive=("max_duty",),
            fixed=NodeParameters.at_start(node, ("max_duty", "deadband")),
        )
        if max_duty > 1.0:
            raise ValueError(f"parameter max_duty must not be above 1, got {max_duty}")
        if deadband >= max_duty:
            # above max_duty every nonzero effort would give full duty
            raise ValueError(
                f"parameter deadband must be below max_duty {max_duty}, got {deadband}"
            )
        # a small noisy effort does not flip the actuator between zero and the deadband duty
        start = float(required("start_effort"))
        stop = float(required("stop_effort"))
        NodeParameters.guard(
            node,
            ["start_effort", "stop_effort"],
            fixed=NodeParameters.at_start(node, ("start_effort", "stop_effort")),
        )
        if not 0.0 <= stop <= start < 1.0:
            raise ValueError(
                "parameter stop_effort must be in [0, start_effort] and start_effort below 1, "
                f"got stop {stop} and start {start}"
            )
        return cls(max_duty, deadband, start, stop)

    def per_joint(self, joints, signs):
        """(joint -> deadband, joint -> cmd_sign) from each joint's settings and default sign."""
        deadbands, cmd_signs = {}, {}
        for joint in JOINTS:
            value = float(joints[joint].get("deadband", self.deadband))
            if not 0.0 <= value < 1.0:
                raise ValueError(
                    f"parameter joints.{joint}.deadband must be in [0, 1), got {value}"
                )
            if value >= self.max_duty:
                raise ValueError(
                    f"parameter joints.{joint}.deadband must be below max_duty "
                    f"{self.max_duty}, got {value}"
                )
            deadbands[joint] = value
            cmd_signs[joint] = float(joints[joint].get("cmd_sign", signs[joint]))
            if not math.isfinite(cmd_signs[joint]):
                raise ValueError(f"parameter joints.{joint}.cmd_sign must be a finite number")
        return deadbands, cmd_signs
