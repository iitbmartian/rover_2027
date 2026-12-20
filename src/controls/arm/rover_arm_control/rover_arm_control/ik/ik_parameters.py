"""The parameters of arm_ik: all live, for the next move, and the checks."""

import math

from rover_arm_kinematics.path.arm_planner import PlanRules
from rover_node_kit.node.live_changes import LIVE, Checks, ParameterTable

from rover_arm_control.motion.joint_view import NAMES
from rover_arm_control.motion.motion_parameters import MotionParameters

POSITIVE = (
    "state_timeout",
    *(f"{kind}.{joint}" for kind in ("joint_speeds", "joint_accelerations") for joint in NAMES),
    "tool.speed",
    "tool.top_speed",
    "tool.acceleration",
    "solver.tolerance",
    "solver.straight_margin",
    "solver.waypoint_spacing",
    "solver.largest_step",
)
START = ("update_rate",)


class IkParameterTable:
    """The check of every parameter of arm_ik. Holds no state.

    Every value but update_rate is live: a move that runs keeps its plan, the next one is planned
    with the new values.

    Example:
        IkParameterTable.build().refusal({"tool.speed": 0.0}, current)     # not above 0: refused
    """

    @staticmethod
    def build():
        """The ParameterTable of the node."""
        rows = {name: (LIVE, Checks.number(name, above=0.0)) for name in POSITIVE}
        rows["start_margin"] = (LIVE, Checks.number("start_margin", at_least=0.0, at_most=0.2))
        half = math.pi / 2.0
        rows["wrist_pitch"] = (LIVE, Checks.number("wrist_pitch", at_least=-half, at_most=half))
        rows["solver.iterations"] = (LIVE, Checks.whole("solver.iterations", 1, 1000))
        rows.update(MotionParameters.rows())
        rows.update({name: Checks.at_start(name) for name in START})
        return ParameterTable(rows, IkParameterTable.problem)

    @staticmethod
    def problem(values):
        """Why these values together are wrong, empty when they fit."""
        speed, top = values.get("tool.speed"), values.get("tool.top_speed")
        if speed is not None and top is not None and speed > top:
            return f"tool.speed {speed} must be at most tool.top_speed {top}"
        return ""

    @staticmethod
    def plan_rules(value):
        """The PlanRules. value: value(name) gives a parameter."""

        def both(kind):
            return tuple(float(value(f"{kind}.{joint}")) for joint in NAMES)

        return PlanRules(
            joint_speeds=both("joint_speeds"),
            joint_accelerations=both("joint_accelerations"),
            tool_acceleration=float(value("tool.acceleration")),
            start_margin=float(value("start_margin")),
            waypoint_spacing=float(value("solver.waypoint_spacing")),
            largest_step=float(value("solver.largest_step")),
        )
