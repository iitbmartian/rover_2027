"""The parameters of arm_joint_control: which change while the arm moves, and the checks."""

from rover_arm_kinematics.joints.arm_axes import AXES
from rover_node_kit.node.live_changes import LIVE, Checks, ParameterTable

from rover_arm_control.motion.motion_parameters import MotionParameters

TOPS = tuple(axis.top for axis in AXES)
RAMPS = ("arm_ramp", "arm_stop_ramp")
RUN = ("speed", "top_speed", "acceleration", "time_limit")  # of arm/run_joint, under run:
START = ("update_rate", "idle_zeros", "pitch_same_way")  # the last one turns the wrist round


class JointParameterTable:
    """The check of every parameter of arm_joint_control. Holds no state.

    Live: the tops, their scale, the ramps, the jog timeout, and what arm/run_joint may do, which
    counts from the next run. At start only: the rate, the zeros
    of an idle arm and which way the wrist turns.

    Example:
        >>> JointParameterTable.build().refusal({"arm_speed_scale": 2.0}, {})
        'arm_speed_scale: 2.0 is above the largest value 1.0'
    """

    @staticmethod
    def build():
        """The ParameterTable of the node."""
        rows = {n: (LIVE, Checks.number(n, at_least=0.0)) for n in (*TOPS, *RAMPS)}
        scale = Checks.number("arm_speed_scale", at_least=0.0, at_most=1.0)
        rows["arm_speed_scale"] = (LIVE, scale)
        rows["jog_timeout"] = (LIVE, Checks.number("jog_timeout", above=0.0))
        rows["state_timeout"] = (LIVE, Checks.number("state_timeout", above=0.0))
        rows.update({f"run.{n}": (LIVE, Checks.number(f"run.{n}", above=0.0)) for n in RUN})
        rows.update(MotionParameters.rows())
        rows.update({n: Checks.at_start(n) for n in START})
        return ParameterTable(rows)
