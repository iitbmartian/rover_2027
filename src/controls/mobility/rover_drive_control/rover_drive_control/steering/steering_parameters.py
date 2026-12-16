"""The parameters of swerve_kinematics: which change while it drives, and the checks."""

from rover_drive_kinematics.swerve.swerve_limits import MODES, SwerveLimits
from rover_node_kit.node.live_changes import LIVE, Checks, ParameterTable

LIMIT_NAMES = tuple(vars(SwerveLimits()))
TIMERS = ("update_rate", "diagnostics_rate")
NUMBERS = (*TIMERS, "command_timeout", "release_settle", "zero_command", *LIMIT_NAMES)
START = (
    "mode",
    "modes",
    *(f"mode_map.{mode}" for mode in MODES),
    "kinematics_file",
    "feedback_msg",
    "cmd_vel_stamped",
    "seed_from_feedback",
)


class SteeringParameterTable:
    """The check of every parameter of swerve_kinematics. Holds no state.

    Live: the limits, the ramps, the timeouts and the rates. At start only: the steering modes, the
    geometry and the message types.

    Example:
        >>> SteeringParameterTable.build().refusal({"max_speed": -1.0}, {})
        'max_speed: -1.0 is below the smallest value 0.0'
    """

    @staticmethod
    def build():
        """The ParameterTable of the node."""
        rows = {name: (LIVE, Checks.number(name, at_least=0.0)) for name in NUMBERS}
        rows.update({name: (LIVE, Checks.number(name, above=0.0)) for name in TIMERS})
        rows.update({name: (LIVE, Checks.start_only(name)) for name in START})
        return ParameterTable(rows)
