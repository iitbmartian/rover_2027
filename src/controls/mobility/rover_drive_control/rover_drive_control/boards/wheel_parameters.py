"""The parameters of wheel_boards: which change at once, which restart the node, and the checks."""

from dataclasses import dataclass

from rover_drive_joints.joint_names import JOINTS
from rover_node_kit.node.live_changes import LIVE, RESTART, Checks, ParameterTable

TARGETS = ("mock", "gazebo", "unity", "real")
MOTORS = ("motor1", "motor2")
MAX_DEPTH = 2147483647
TOPIC_KEYS = ("command", "state", "health")
SWITCHES = ("feedback_on_complete", "require_health", "send_on_arrival", "brake_hold")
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
    "steer_rate_window",
    "health_timeout",
    "restart_delay",
)


class WheelParameterTable:
    """The kind and the check of every parameter of wheel_boards. Holds no state.

    Live, applied at once: the duty values (max_duty, deadband, start_effort, stop_effort, the
    joints' own deadband), the pacing (update_rate, min_send_interval, repeat_after),
    effort_timeout,
    the windows (feedback_max_wait, max_stamp_offset, steer_rate_window) and the timeouts
    (source_timeout, health_timeout), and restart_delay.
    Restart, rebuilt restart_delay after the first change: feedback_source, the switches, the
    depths, the topics, the wheel map, the signs (joints.<joint>.cmd_sign and
    read_sign) and the read scales (joints.<joint>.read_scale).

    Example:
        table = WheelParameterTable.build()
        table.refusal({"start_effort": 0.001}, current)  # below stop_effort: refused
    """

    @staticmethod
    def build():
        """The ParameterTable of the node."""
        rows = {}
        for name in POSITIVE:
            rows[name] = (LIVE, Checks.number(name, above=0.0))
        rows["max_duty"] = (LIVE, Checks.number("max_duty", above=0.0, at_most=1.0))
        rows["deadband"] = (LIVE, Checks.number("deadband", at_least=0.0, below=1.0))
        rows["start_effort"] = (LIVE, Checks.number("start_effort", at_least=0.0, below=1.0))
        rows["stop_effort"] = (LIVE, Checks.number("stop_effort", at_least=0.0, below=1.0))
        rows["feedback_source"] = (RESTART, Checks.one_of("feedback_source", TARGETS))
        rows["publish_on_new_data"] = (RESTART, Checks.flag("publish_on_new_data"))
        for name in SWITCHES:
            rows[name] = (RESTART, Checks.flag(name))
        for name in DEPTHS:
            rows[name] = (RESTART, Checks.whole(name, 1, MAX_DEPTH))
        for key in TOPIC_KEYS:
            rows[f"topics.{key}"] = (RESTART, Checks.topic(f"topics.{key}", needs="{w}"))
        for key in ("steer_motor", "drive_motor"):
            rows[f"wheel.{key}"] = (RESTART, Checks.one_of(f"wheel.{key}", MOTORS))
        for joint in JOINTS:
            name = f"joints.{joint}.deadband"
            rows[name] = (LIVE, Checks.number(name, at_least=0.0, below=1.0))
            name = f"joints.{joint}.cmd_sign"
            rows[name] = (RESTART, Checks.sign(name))
            name = f"joints.{joint}.read_sign"
            rows[name] = (RESTART, Checks.sign(name))
            name = f"joints.{joint}.read_scale"
            rows[name] = (RESTART, Checks.number(name, above=0.0))
        return ParameterTable(rows, WheelParameterTable.problem)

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


@dataclass(frozen=True)
class WheelBoardSettings:
    """What wheel_boards rebuilds on a restart: the switches, depths, topics, wheel map and signs.

    Example:
        settings = WheelBoardSettings.read(node.get_parameter_value, joints)
        settings.topics["command"].replace("{w}", "fr")
    """

    source: str
    on_complete: bool
    on_arrival: bool
    brake_hold: bool
    require_health: bool
    publish_on_new_data: bool
    state_depth: int
    command_depth: int
    topics: dict
    steer_motor: str
    drive_motor: str
    cmd_sign: dict
    read_sign: dict
    read_scale: dict

    @classmethod
    def read(cls, get, joints):
        """Read and check. get(name) is a value that must be set; joints is {name: value} of the
        parameters under joints. Raises ValueError that names the parameter."""
        table = WheelParameterTable.build()
        names = [
            "feedback_source",
            "publish_on_new_data",
            *SWITCHES,
            *DEPTHS,
            *(f"topics.{k}" for k in TOPIC_KEYS),
            "wheel.steer_motor",
            "wheel.drive_motor",
        ]
        values = {name: get(name) for name in names}
        signs = {j: joints.get(f"{j}.cmd_sign", 1.0) for j in JOINTS}
        values.update({f"joints.{j}.cmd_sign": s for j, s in signs.items()})
        reads = {j: joints.get(f"{j}.read_sign", 1.0) for j in JOINTS}
        values.update({f"joints.{j}.read_sign": s for j, s in reads.items()})
        scales = {j: joints.get(f"{j}.read_scale", 1.0) for j in JOINTS}
        values.update({f"joints.{j}.read_scale": s for j, s in scales.items()})
        for name, value in values.items():
            why = table.rows[name][1](value)
            if why:
                raise ValueError(f"parameter {why}")
        why = WheelParameterTable.problem(values)
        if why:
            raise ValueError(f"parameter {why}")
        return cls(
            source=values["feedback_source"],
            on_complete=values["feedback_on_complete"],
            on_arrival=values["send_on_arrival"],
            brake_hold=values["brake_hold"],
            require_health=values["require_health"],
            publish_on_new_data=values["publish_on_new_data"],
            state_depth=int(values["state_depth"]),
            command_depth=int(values["command_depth"]),
            topics={k: values[f"topics.{k}"] for k in TOPIC_KEYS},
            steer_motor=values["wheel.steer_motor"],
            drive_motor=values["wheel.drive_motor"],
            cmd_sign={j: float(s) for j, s in signs.items()},
            read_sign={j: float(s) for j, s in reads.items()},
            read_scale={j: float(s) for j, s in scales.items()},
        )
