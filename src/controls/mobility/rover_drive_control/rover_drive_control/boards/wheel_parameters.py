"""The parameters of wheel_boards: which change at once, which restart the node, and the checks."""

from rover_drive_joints.joint_names import JOINTS
from rover_node_kit.node.live_changes import LIVE, RESTART, Checks, ParameterTable

from rover_drive_control.calibration.calibration_parameters import CalibrationParameters
from rover_drive_control.estimation.estimation_parameters import EstimationParameters

TARGETS = ("mock", "gazebo", "unity", "real")
MOTORS = ("motor1", "motor2")
MAX_DEPTH = 2147483647
TOPIC_KEYS = ("command", "state", "health")
DEPTHS = ("state_depth", "command_depth")
# a time or a rate: above zero
POSITIVE = (
    "update_rate",
    "min_send_interval",
    "repeat_after",
    "effort_timeout",
    "feedback_max_wait",
    "max_stamp_offset",
    "source_timeout",
    "health_timeout",
    "restart_delay",
)


class WheelParameterTable:
    """The kind and the check of every parameter of wheel_boards. Holds no state.

    Live, applied at once: the duty values, the pacing, the timeouts and windows, restart_delay, the
    estimators (EstimationParameters) and the calibration (CalibrationParameters).
    Restart, rebuilt restart_delay after the first change: feedback_source, require_health, the
    depths, the topics, the wheel map, and each joint's cmd_sign, read_sign and read_scale.

    Example:
        table = WheelParameterTable.build()
        table.refusal({"start_effort": 0.001}, current)  # below stop_effort: refused
    """

    @staticmethod
    def build():
        """The ParameterTable of the node."""
        rows = {name: (LIVE, Checks.number(name, above=0.0)) for name in POSITIVE}
        rows["max_duty"] = (LIVE, Checks.number("max_duty", above=0.0, at_most=1.0))
        for name in ("deadband", "start_effort", "stop_effort"):
            rows[name] = (LIVE, Checks.number(name, at_least=0.0, below=1.0))
        rows.update(EstimationParameters.rows())
        rows.update(CalibrationParameters.rows())
        rows["feedback_source"] = (RESTART, Checks.one_of("feedback_source", TARGETS))
        rows["require_health"] = (RESTART, Checks.flag("require_health"))
        for name in DEPTHS:
            rows[name] = (RESTART, Checks.whole(name, 1, MAX_DEPTH))
        for key in TOPIC_KEYS:
            rows[f"topics.{key}"] = (RESTART, Checks.topic(f"topics.{key}", needs="{w}"))
        for key in ("steer_motor", "drive_motor"):
            rows[f"wheel.{key}"] = (RESTART, Checks.one_of(f"wheel.{key}", MOTORS))
        for joint in JOINTS:
            rows.update(WheelParameterTable._joint_rows(f"joints.{joint}"))
        return ParameterTable(rows, WheelParameterTable.problem)

    @staticmethod
    def _joint_rows(joint):
        return {
            f"{joint}.deadband": (
                LIVE,
                Checks.number(f"{joint}.deadband", at_least=0.0, below=1.0),
            ),
            f"{joint}.cmd_sign": (RESTART, Checks.sign(f"{joint}.cmd_sign")),
            f"{joint}.read_sign": (RESTART, Checks.sign(f"{joint}.read_sign")),
            f"{joint}.read_scale": (RESTART, Checks.number(f"{joint}.read_scale", above=0.0)),
        }

    @staticmethod
    def deadbands(values):
        """Joint -> its deadband: its own, else the common one."""
        return {j: values.get(f"joints.{j}.deadband", values.get("deadband")) for j in JOINTS}

    @staticmethod
    def problem(values):
        """Why these values together are wrong, empty when they fit. A value not given is not
        checked."""
        max_duty, start, stop = (values.get(n) for n in ("max_duty", "start_effort", "stop_effort"))
        if max_duty is not None:
            for joint, deadband in WheelParameterTable.deadbands(values).items():
                if deadband is not None and deadband >= max_duty:
                    return f"the deadband of {joint}, {deadband}, must be below max_duty {max_duty}"
        if start is not None and stop is not None and stop > start:
            return f"stop_effort {stop} must not be above start_effort {start}"
        return WheelParameterTable._pacing(values) or WheelParameterTable._motors(values)

    @staticmethod
    def _pacing(values):
        rate, minimum, repeat, timeout = (
            values.get(n)
            for n in ("update_rate", "min_send_interval", "repeat_after", "effort_timeout")
        )
        if rate is None or minimum is None or repeat is None or timeout is None:
            return ""
        period = 1.0 / rate
        if not 0.0 < minimum <= period:
            return f"min_send_interval {minimum} must be above 0 and at most {period:g} s"
        if not period <= repeat <= timeout:
            return f"repeat_after {repeat} must be {period:g} s to effort_timeout {timeout:g} s"
        return ""

    @staticmethod
    def _motors(values):
        steer, drive = values.get("wheel.steer_motor"), values.get("wheel.drive_motor")
        if steer is not None and steer == drive:
            return "wheel.steer_motor and wheel.drive_motor must differ"
        return ""
