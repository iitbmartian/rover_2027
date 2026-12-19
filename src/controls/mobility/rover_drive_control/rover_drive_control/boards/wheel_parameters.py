"""The parameters of wheel_boards: which change at once, which restart the node, and the checks."""

import math
from dataclasses import dataclass, replace

from rover_drive_joints.joint_names import JOINTS
from rover_node_kit.node.live_changes import LIVE, RESTART, Checks, ParameterTable
from rover_node_kit.values.wheels import WHEELS

from rover_drive_control.boards.wheel_track import WheelTrackSettings
from rover_drive_control.calibration.wheel_calibration import MotorCalibration, WheelCalibration
from rover_drive_control.estimation.drive_counter import DriveCounterSettings
from rover_drive_control.estimation.speed_average import SpeedAverageSettings
from rover_drive_control.estimation.steer_filter import SteerFilterNoise, SteerFilterSettings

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
    "drive_rate_window",
    "drive_speed_weight_period",
    "health_timeout",
    "restart_delay",
    "run.default_duty",
    "run.max_duty",
    "run.default_duration",
    "run.max_duration",
)
# how the drive speed is taken from the counts
DRIVE_SPEED = ("drive_rate_window", "drive_speed_new_weight", "drive_speed_weight_period")
# the steering filter's values, each above zero; the first five are the noise (rad units)
STEER_FILTER = (
    "q_angle",
    "q_rate",
    "r_encoder",
    "r_magnet",
    "r_rate",
    "motor_time_constant",
    "slip_limit",
    "slip_hold",
    "magnet_timeout",
    "encoder_stall",
    "max_step",
)
# a wheel's own value of these replaces the common one: its sensors differ
PER_WHEEL = ("r_magnet", "r_rate")
# calibration.<wheel>.<motor>.<key>: what MotorCalibration takes, then the record of the measurement
CALIBRATED = {
    "steer": ("magnet_zero", "magnet_sign", "magnet_to_quad_offset", "backlash"),
    "drive": (),
}
CALIBRATED_BOTH = ("quad_sign", "quad_counts_per_turn", "current_offset", "current_gain")
RECORD = ("status", "date", "method")
STATUSES = ("verified", "unverified")


def calibration_names(wheel, motor):
    """The parameter names of one motor's calibration."""
    keys = (*CALIBRATED[motor], *CALIBRATED_BOTH, *RECORD)
    return {key: f"calibration.{wheel}.{motor}.{key}" for key in keys}


class CalibrationChecks:
    """The check of each calibration parameter."""

    @staticmethod
    def rows():
        """{parameter name: (LIVE, its check)} of every motor's calibration."""
        return {
            name: (LIVE, CalibrationChecks.of(name, key))
            for wheel in WHEELS
            for motor in CALIBRATED
            for key, name in calibration_names(wheel, motor).items()
        }

    @staticmethod
    def of(name, key):
        return {
            "magnet_zero": Checks.whole(name, 0, 4095),
            "magnet_sign": Checks.sign(name),
            "quad_sign": Checks.sign(name),
            "quad_counts_per_turn": Checks.number(name, at_least=0.0),
            "magnet_to_quad_offset": Checks.number(name),
            "backlash": Checks.number(name, at_least=0.0, at_most=10.0),
            "current_offset": Checks.number(name),
            "current_gain": Checks.number(name, above=0.0),
            "status": Checks.one_of(name, STATUSES),
            "date": CalibrationChecks.text(name),
            "method": CalibrationChecks.text(name),
        }[key]

    @staticmethod
    def text(name):
        def check(value):
            return "" if isinstance(value, str) else f"{name}: {value!r} is not text"

        return check


class WheelParameterTable:
    """The kind and the check of every parameter of wheel_boards. Holds no state.

    Live, applied at once: the duty values (max_duty, deadband, start_effort, stop_effort, the
    joints' own deadband), the pacing (update_rate, min_send_interval, repeat_after),
    effort_timeout,
    the windows (feedback_max_wait, max_stamp_offset, drive_rate_window), the average of the drive
    speed (drive_speed_new_weight, drive_speed_weight_period) and the timeouts
    (source_timeout, health_timeout), restart_delay, and every steer_filter.<value> with the
    steer_filter.<wheel>.r_magnet and r_rate of each wheel.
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
        rows["run.record_folder"] = (LIVE, CalibrationChecks.text("run.record_folder"))
        rows["max_duty"] = (LIVE, Checks.number("max_duty", above=0.0, at_most=1.0))
        name = "drive_speed_new_weight"
        rows[name] = (LIVE, Checks.number(name, above=0.0, at_most=1.0))
        rows["deadband"] = (LIVE, Checks.number("deadband", at_least=0.0, below=1.0))
        rows["start_effort"] = (LIVE, Checks.number("start_effort", at_least=0.0, below=1.0))
        rows["stop_effort"] = (LIVE, Checks.number("stop_effort", at_least=0.0, below=1.0))
        rows["feedback_source"] = (RESTART, Checks.one_of("feedback_source", TARGETS))
        rows["publish_on_new_data"] = (RESTART, Checks.flag("publish_on_new_data"))
        rows["steer_end_stop"] = (LIVE, Checks.flag("steer_end_stop"))
        for name in SWITCHES:
            rows[name] = (RESTART, Checks.flag(name))
        for name in DEPTHS:
            rows[name] = (RESTART, Checks.whole(name, 1, MAX_DEPTH))
        for key in TOPIC_KEYS:
            rows[f"topics.{key}"] = (RESTART, Checks.topic(f"topics.{key}", needs="{w}"))
        for key in ("steer_motor", "drive_motor"):
            rows[f"wheel.{key}"] = (RESTART, Checks.one_of(f"wheel.{key}", MOTORS))
        for key in STEER_FILTER:
            name = f"steer_filter.{key}"
            rows[name] = (LIVE, Checks.number(name, above=0.0))
        for wheel in WHEELS:
            for key in PER_WHEEL:
                name = f"steer_filter.{wheel}.{key}"
                rows[name] = (LIVE, Checks.number(name, above=0.0))
        rows.update(CalibrationChecks.rows())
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


class WheelEstimation:
    """The settings of every wheel's estimators, from the live values and the encoders' counts.

    Example:
        settings = WheelEstimation.read(node.get_parameter_value, node.has_parameter, encoders)
        settings["fr"].steer.noise.r_magnet
    """

    @staticmethod
    def names():
        """The values that must be set: those of the drive speed and the common steering filter."""
        return [*DRIVE_SPEED, *(f"steer_filter.{k}" for k in STEER_FILTER)]

    @staticmethod
    def read(get, has, encoders):
        """{wheel: WheelTrackSettings}. get(name) is a value that must be set, has(name) tells
        whether a wheel's own value is set, encoders is the encoders block of rover_motors.yaml.
        Raises ValueError that names the parameter."""
        table = WheelParameterTable.build()
        common = {name: float(get(name)) for name in WheelEstimation.names()}
        for name, value in common.items():
            why = table.rows[name][1](value)
            if why:
                raise ValueError(f"parameter {why}")
        return {w: WheelEstimation._wheel(w, common, get, has, encoders, table) for w in WHEELS}

    @staticmethod
    def _wheel(wheel, common, get, has, encoders, table):
        values = {k: common[f"steer_filter.{k}"] for k in STEER_FILTER}
        for key in PER_WHEEL:
            name = f"steer_filter.{wheel}.{key}"
            if has(name):
                values[key] = float(get(name))
                why = table.rows[name][1](values[key])
                if why:
                    raise ValueError(f"parameter {why}")
        noise = SteerFilterNoise(
            **{k: values[k] for k in ("q_angle", "q_rate", "r_encoder", "r_magnet", "r_rate")}
        )
        steer = SteerFilterSettings(
            noise=noise,
            magnet_counts_per_rev=float(encoders["steer_mag_counts_per_rev"]),
            encoder_counts_per_rev=float(encoders["steer_quad_counts_per_rev"]),
            **{k: values[k] for k in STEER_FILTER[5:]},
        )
        calibration = WheelCalibration(
            steer=WheelEstimation._motor(wheel, "steer", get, has, table),
            drive=WheelEstimation._motor(wheel, "drive", get, has, table),
        )
        name = calibration_names(wheel, "steer")["backlash"]
        if has(name):
            steer = replace(steer, backlash=math.radians(float(get(name))))
        if calibration.steer.quad_counts_per_turn:
            counts = calibration.steer.quad_counts_per_turn
            steer = replace(steer, encoder_counts_per_rev=counts)
        ticks = calibration.drive.quad_counts_per_turn or float(encoders["drive_ticks_per_rev"])
        average = SpeedAverageSettings(
            new_weight=common["drive_speed_new_weight"],
            weight_period=common["drive_speed_weight_period"],
        )
        window = common["drive_rate_window"]
        drive = DriveCounterSettings(ticks_per_rev=ticks, rate_window=window, average=average)
        return WheelTrackSettings(drive=drive, steer=steer, calibration=calibration)

    @staticmethod
    def _motor(wheel, motor, get, has, table):
        """The MotorCalibration of the values that are set; a value left out changes nothing."""
        found = {}
        for key, name in calibration_names(wheel, motor).items():
            if not has(name):
                continue
            value = get(name)
            why = table.rows[name][1](value)
            if why:
                raise ValueError(f"parameter {why}")
            found[key] = value
        status = found.pop("status", "unverified")
        for key in ("date", "method", "magnet_to_quad_offset", "backlash"):  # not the sensor's
            found.pop(key, None)
        for key in ("magnet_zero", "magnet_sign", "quad_sign"):
            if key in found:
                found[key] = int(found[key])
        return MotorCalibration(verified=status == "verified", **found)
