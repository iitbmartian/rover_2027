"""The parameters of the estimators of wheel_joints: their checks, and each wheel's settings."""

from rover_node_kit.node.live_changes import LIVE, Checks
from rover_node_kit.values.wheels import WHEELS

from rover_joints.wheels.drive.drive_counter import DriveCounterSettings
from rover_joints.wheels.drive.speed_average import SpeedAverageSettings
from rover_joints.wheels.parameters.filter_parameters import FilterParameters
from rover_joints.wheels.parameters.sensor_parameters import SensorParameters
from rover_joints.wheels.steering.steer_filter import SteerFilterSettings
from rover_joints.wheels.wheel_track import WheelTrackSettings

RATE_WINDOW = "drive_rate_window"
NEW_WEIGHT = "drive_speed_new_weight"  # the share of a new drive speed, at most 1
WEIGHT_PERIOD = "drive_speed_weight_period"
MAGNET_COUNTS = "steer.magnet_counts_per_turn"
AS5600_COUNTS = 4096.0  # what the calibration and the agreement check assume
# of one joint kind, steer or drive: the encoder and its gear, a wheel may differ in them
JOINT_COUNTS = ("encoder_counts_per_motor_turn", "gear_ratio")
LIMITS = (
    "motor_time_constant",
    "slip_limit",
    "slip_hold",
    "magnet_timeout",
    "encoder_stall",
    "max_step",
)
NUMBERS = (
    RATE_WINDOW,
    NEW_WEIGHT,
    WEIGHT_PERIOD,
    MAGNET_COUNTS,
    *(f"{kind}.{key}" for kind in ("steer", "drive") for key in JOINT_COUNTS),
)


class EstimationParameters:
    """Every value is live and above zero, and the drive_speed_new_weight at most 1. The noise of
    the steering filter and the sensor calibration are read beside them. Holds no state.

    Example:
        settings = EstimationParameters.read(get, node.has_parameter)
        settings["fr"].steer.noise.r_magnet
    """

    @staticmethod
    def rows():
        """{parameter name: (LIVE, its check)}."""
        names = [*NUMBERS, *(f"steer_filter.{key}" for key in LIMITS)]
        names += [
            f"joints.{wheel}_{kind}.{key}"
            for wheel in WHEELS
            for kind in ("steer", "drive")
            for key in JOINT_COUNTS
        ]
        rows = {name: (LIVE, EstimationParameters._check(name)) for name in names}
        rows.update(FilterParameters.rows())
        rows.update(SensorParameters.rows())
        return rows

    @staticmethod
    def read(get, has):
        """{wheel: WheelTrackSettings}. get(name) is a value that must be set, has(name) tells
        whether an optional value is set. ValueError names a wrong parameter."""
        return {wheel: EstimationParameters._wheel(wheel, get, has) for wheel in WHEELS}

    @staticmethod
    def _check(name):
        if name == NEW_WEIGHT:
            return Checks.number(name, above=0.0, at_most=1.0)
        return Checks.number(name, above=0.0)

    @staticmethod
    def _number(name, get):
        value = float(get(name))
        why = EstimationParameters._check(name)(value)
        if why:
            raise ValueError(f"parameter {why}")
        return value

    @staticmethod
    def counts_per_turn(wheel, kind, calibration, get, has):
        """Counts of one turn of a joint: the measured value of the wheel when the calibration holds
        one, else the encoder's counts per motor turn times the gear ratio, the wheel's own value
        of either when it has one."""
        if calibration.quad_counts_per_turn:
            return calibration.quad_counts_per_turn
        value = 1.0
        for key in JOINT_COUNTS:
            own = f"joints.{wheel}_{kind}.{key}"
            value *= EstimationParameters._number(own if has(own) else f"{kind}.{key}", get)
        return value

    @staticmethod
    def _wheel(wheel, get, has):
        calibration = SensorParameters.read(wheel, get, has)
        number = EstimationParameters._number
        limits = {key: number(f"steer_filter.{key}", get) for key in LIMITS}
        if number(MAGNET_COUNTS, get) != AS5600_COUNTS:
            raise ValueError(f"parameter {MAGNET_COUNTS} must be {AS5600_COUNTS:g}, the AS5600")
        steer_counts = EstimationParameters.counts_per_turn(
            wheel, "steer", calibration.steer, get, has
        )
        steer = SteerFilterSettings(
            noise=FilterParameters.read(wheel, get, has),
            encoder_counts_per_rev=steer_counts,
            backlash=SensorParameters.backlash(wheel, get, has),
            **limits,
        )
        average = SpeedAverageSettings(
            new_weight=number(NEW_WEIGHT, get), weight_period=number(WEIGHT_PERIOD, get)
        )
        ticks = EstimationParameters.counts_per_turn(wheel, "drive", calibration.drive, get, has)
        drive = DriveCounterSettings(
            ticks_per_rev=ticks, rate_window=number(RATE_WINDOW, get), average=average
        )
        return WheelTrackSettings(
            drive=drive,
            steer=steer,
            calibration=calibration,
            filter_verified=FilterParameters.verified(wheel, get, has),
        )
