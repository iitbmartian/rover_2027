"""The parameters of the estimators of wheel_boards: their checks, and each wheel's settings."""

from dataclasses import replace

from rover_node_kit.node.live_changes import LIVE, Checks
from rover_node_kit.values.wheels import WHEELS

from rover_drive_control.calibration.calibration_parameters import CalibrationParameters
from rover_drive_control.estimation.drive_counter import DriveCounterSettings
from rover_drive_control.estimation.speed_average import SpeedAverageSettings
from rover_drive_control.estimation.steer_filter import SteerFilterNoise, SteerFilterSettings
from rover_drive_control.estimation.wheel_track import WheelTrackSettings

RATE_WINDOW = "drive_rate_window"
NEW_WEIGHT = "drive_speed_new_weight"  # the share of a new drive speed, at most 1
WEIGHT_PERIOD = "drive_speed_weight_period"
NOISE = ("q_angle", "q_rate", "r_encoder", "r_magnet", "r_rate")  # rad units
TIMES_AND_LIMITS = (
    "motor_time_constant",
    "slip_limit",
    "slip_hold",
    "magnet_timeout",
    "encoder_stall",
    "max_step",
)
STEER_FILTER = (*NOISE, *TIMES_AND_LIMITS)
# a wheel's own value of these replaces the common one: its sensors differ
PER_WHEEL = ("r_magnet", "r_rate")


class EstimationParameters:
    """Every value is live and above zero, and the drive_speed_new_weight at most 1. Holds no state.

    Example:
        settings = EstimationParameters.read(get, node.has_parameter, encoders)
        settings["fr"].steer.noise.r_magnet
    """

    @staticmethod
    def rows():
        """{parameter name: (LIVE, its check)}."""
        names = [RATE_WINDOW, NEW_WEIGHT, WEIGHT_PERIOD]
        names += [f"steer_filter.{key}" for key in STEER_FILTER]
        names += [f"steer_filter.{wheel}.{key}" for wheel in WHEELS for key in PER_WHEEL]
        return {name: (LIVE, EstimationParameters._check(name)) for name in names}

    @staticmethod
    def read(get, has, encoders):
        """{wheel: WheelTrackSettings}. get(name) is a value that must be set, has(name) tells
        whether a wheel's own value is set, encoders is the encoders block of rover_motors.yaml.
        ValueError names a wrong parameter."""
        return {wheel: EstimationParameters._wheel(wheel, get, has, encoders) for wheel in WHEELS}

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
    def _filter_value(wheel, key, get, has):
        own = f"steer_filter.{wheel}.{key}"
        name = own if key in PER_WHEEL and has(own) else f"steer_filter.{key}"
        return EstimationParameters._number(name, get)

    @staticmethod
    def _wheel(wheel, get, has, encoders):
        calibration = CalibrationParameters.read(wheel, get, has)
        values = {
            key: EstimationParameters._filter_value(wheel, key, get, has) for key in STEER_FILTER
        }
        steer = SteerFilterSettings(
            noise=SteerFilterNoise(**{key: values[key] for key in NOISE}),
            magnet_counts_per_rev=float(encoders["steer_mag_counts_per_rev"]),
            encoder_counts_per_rev=float(encoders["steer_quad_counts_per_rev"]),
            backlash=CalibrationParameters.backlash(wheel, get, has),
            **{key: values[key] for key in TIMES_AND_LIMITS},
        )
        if calibration.steer.quad_counts_per_turn:
            counts = calibration.steer.quad_counts_per_turn
            steer = replace(steer, encoder_counts_per_rev=counts)
        ticks = calibration.drive.quad_counts_per_turn or float(encoders["drive_ticks_per_rev"])
        window = EstimationParameters._number(RATE_WINDOW, get)
        average = SpeedAverageSettings(
            new_weight=EstimationParameters._number(NEW_WEIGHT, get),
            weight_period=EstimationParameters._number(WEIGHT_PERIOD, get),
        )
        drive = DriveCounterSettings(ticks_per_rev=ticks, rate_window=window, average=average)
        return WheelTrackSettings(drive=drive, steer=steer, calibration=calibration)
