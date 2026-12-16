"""The parameters of wheel_controller: which change while the loops run, and the checks."""

from rover_drive_joints.joint_names import JOINTS
from rover_node_kit.node.live_changes import LIVE, Checks, ParameterTable

from rover_drive_control.pid.pid_gains import GAIN_FIELDS

TIMERS = ("update_rate", "diagnostics_rate", "state_rate")
POSITIVE = (*TIMERS, "feedback_timeout", "setpoint_timeout", "stale_log_period")
NOT_NEGATIVE = ("sync_max_dt", "steer_release", "remote_reset_time")
SWITCHES = ("cos_scaling", "brake_hold", "stale_brake")
START = ("remote", "remote_config_period", "sync_to_feedback", "feedback_msg")


class LoopParameterTable:
    """The check of every parameter of wheel_controller. Holds no state.

    Live: every gain of steer, drive and a single joint, the rates, the timeouts and the switches.
    At start only: who runs the loops and on which message.

    Example:
        >>> LoopParameterTable.build().refusal({"steer.kp": -1.0}, {})
        'steer.kp: -1.0 is below the smallest value 0.0'
    """

    @staticmethod
    def build():
        """The ParameterTable of the node."""
        rows = {name: (LIVE, Checks.number(name, above=0.0)) for name in POSITIVE}
        rows.update({name: (LIVE, Checks.number(name, at_least=0.0)) for name in NOT_NEGATIVE})
        rows.update({name: (LIVE, Checks.flag(name)) for name in SWITCHES})
        rows.update({name: (LIVE, Checks.start_only(name)) for name in START})
        for group in ("steer", "drive", *JOINTS):
            for gain in GAIN_FIELDS:
                name = f"{group}.{gain}"
                most = 1.0 if gain == "out_limit" else None
                rows[name] = (LIVE, Checks.number(name, at_least=0.0, at_most=most))
        return ParameterTable(rows)
