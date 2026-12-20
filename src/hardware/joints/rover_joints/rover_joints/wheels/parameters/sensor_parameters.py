"""The parameters sensors.<wheel>.<motor>.<key> of wheel_joints: their checks, and the calibration
they describe. The values are in configs/joints/mobility/calibration/sensors.yaml."""

import math

from rover_node_kit.node.live_changes import LIVE, Checks
from rover_node_kit.values.wheels import WHEELS

from rover_joints.calibration.harmonic_correction import HarmonicCorrection
from rover_joints.calibration.wheel_calibration import MotorCalibration, WheelCalibration

# the magnet's error over a turn: parameter -> the HarmonicCorrection field, in AS5600 counts
HARMONICS = {f"harmonic_{name}": name for name in ("a1", "b1", "a2", "b2")}
MAX_HARMONIC = 512.0  # 45 degrees
MAX_COUPLING = 1.0e6  # drive counts per steering turn, far above any gear train
# what MotorCalibration takes, then the record of the measurement
KEYS = {
    "steer": (
        "magnet_zero",
        "magnet_sign",
        "gyro_sign",
        "gyro_scale",
        "backlash",
        *HARMONICS,
    ),
    "drive": ("coupling",),
}
KEYS_OF_BOTH = ("quad_sign", "counts_per_turn")
RECORD = ("status", "date", "method")
STATUSES = ("verified", "unverified")
WHOLE = ("magnet_zero", "magnet_sign", "quad_sign", "gyro_sign")
NOT_OF_THE_SENSOR = ("date", "method", "backlash")
RENAMED = {"counts_per_turn": "quad_counts_per_turn"}


class SensorParameters:
    """Holds no state.

    Example:
        rows = SensorParameters.rows()  # of the ParameterTable
        calibration = SensorParameters.read("fr", get, has)
        calibration.steer.magnet(raw)
    """

    @staticmethod
    def names(wheel, motor):
        """{key: parameter name} of one motor's calibration."""
        keys = (*KEYS[motor], *KEYS_OF_BOTH, *RECORD)
        return {key: f"sensors.{wheel}.{motor}.{key}" for key in keys}

    @staticmethod
    def rows():
        """{parameter name: (LIVE, its check)} of every motor's calibration."""
        return {
            name: (LIVE, SensorParameters._check(name, key))
            for wheel in WHEELS
            for motor in KEYS
            for key, name in SensorParameters.names(wheel, motor).items()
        }

    @staticmethod
    def _check(name, key):
        if key in HARMONICS:
            return Checks.number(name, at_least=-MAX_HARMONIC, at_most=MAX_HARMONIC)
        return {
            "magnet_zero": Checks.whole(name, 0, 4095),
            "magnet_sign": Checks.sign(name),
            "quad_sign": Checks.sign(name),
            "gyro_sign": Checks.sign(name),
            "gyro_scale": Checks.number(name, above=0.0, at_most=100.0),
            "counts_per_turn": Checks.number(name, at_least=0.0),
            "coupling": Checks.number(name, at_least=-MAX_COUPLING, at_most=MAX_COUPLING),
            "backlash": Checks.number(name, at_least=0.0, at_most=10.0),
            "status": Checks.one_of(name, STATUSES),
            "date": SensorParameters._text(name),
            "method": SensorParameters._text(name),
        }[key]

    @staticmethod
    def _text(name):
        def check(value):
            return "" if isinstance(value, str) else f"{name}: {value!r} is not text"

        return check

    @staticmethod
    def read(wheel, get, has):
        """The WheelCalibration of the values that are set; a value left out changes nothing.
        ValueError names a wrong parameter."""
        return WheelCalibration(
            steer=SensorParameters._motor(wheel, "steer", get, has),
            drive=SensorParameters._motor(wheel, "drive", get, has),
        )

    @staticmethod
    def backlash(wheel, get, has):
        """rad of play in the gears of a steering, 0 until it was measured."""
        name = SensorParameters.names(wheel, "steer")["backlash"]
        return math.radians(float(get(name))) if has(name) else 0.0

    @staticmethod
    def _motor(wheel, motor, get, has):
        found = {}
        for key, name in SensorParameters.names(wheel, motor).items():
            if not has(name):
                continue
            found[key] = get(name)
            why = SensorParameters._check(name, key)(found[key])
            if why:
                raise ValueError(f"parameter {why}")
        verified = found.pop("status", "unverified") == "verified"
        for key in NOT_OF_THE_SENSOR:
            found.pop(key, None)
        harmonics = HarmonicCorrection(
            **{field: float(found.pop(key)) for key, field in HARMONICS.items() if key in found}
        )
        values = {
            RENAMED.get(key, key): int(value) if key in WHOLE else value
            for key, value in found.items()
        }
        return MotorCalibration(verified=verified, harmonics=harmonics, **values)
