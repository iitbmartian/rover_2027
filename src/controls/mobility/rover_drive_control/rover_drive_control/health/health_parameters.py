"""The parameters of mobility_health: which change while it runs, and the checks."""

from rover_node_kit.node.live_changes import LIVE, Checks, ParameterTable

LIMIT_NAMES = (
    "command_timeout",
    "setpoint_timeout",
    "cmd_vel_timeout",
    "rate_window",
)
START = ("rate_window", "publish_rate", "feedback_msg", "cmd_vel_stamped", "remote")


class HealthParameterTable:
    """The check of every parameter of mobility_health. Holds no state.

    Live: the ages and what counts as no motion. At start only: the rest.

    Example:
        >>> HealthParameterTable.build().refusal({"setpoint_timeout": 0.0}, {})
        'setpoint_timeout: 0.0 is not above 0.0'
    """

    @staticmethod
    def build():
        """The ParameterTable of the node."""
        rows = {n: (LIVE, Checks.number(n, above=0.0)) for n in LIMIT_NAMES}
        rows["zero_command"] = (LIVE, Checks.number("zero_command", at_least=0.0))
        rows.update({n: Checks.at_start(n) for n in START})
        return ParameterTable(rows)
