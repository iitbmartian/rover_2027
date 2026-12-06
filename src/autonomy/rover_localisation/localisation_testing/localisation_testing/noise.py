"""The sensor noise that can be set for a test, as changes to localization_base.yaml. No ROS here.

A test never edits the base file: it writes a changed copy for the run, which the simulator, the
wheel chain, the GPS conversion and every filter are started with (base_config_file).
"""

import math
from pathlib import Path
from typing import NamedTuple

import yaml
from rover_localization_base.base_settings import load_base


class Field(NamedTuple):
    label: str
    path: tuple  # the keys into the base file, an int picks an element of a list
    above_zero: bool = False  # a variance, which may not be 0


FIELDS = {
    "wheel_speed": Field("wheel speed noise, rad/s", ("wheels", "noise", "noise_stddev")),
    "steering": Field("steering noise, rad", ("wheels", "noise", "steer_noise_stddev")),
    "gps_horizontal": Field("GPS horizontal noise, m", ("gps", "horizontal_stddev")),
    "gps_vertical": Field("GPS vertical noise, m", ("gps", "vertical_stddev")),
    "imu_gyro": Field("IMU gyro noise, rad/s", ("imu", "gyro_noise_stddev")),
    "imu_accel": Field("IMU accelerometer noise, m/s²", ("imu", "accel_noise_stddev")),
    "imu_tilt_variance": Field(
        "IMU roll and pitch variance, rad²", ("imu", "orientation_variance", (0, 1)), True
    ),
    "imu_yaw_variance": Field(
        "IMU yaw variance, rad²", ("imu", "orientation_variance", (2,)), True
    ),
}


def _at(settings, path):
    """(the container, its keys) that a path of a field points to."""
    *way, last = path
    for key in way:
        settings = settings[key]
    return settings, last if isinstance(last, tuple) else (last,)


def values(base):
    """{field: value} as the settings have it."""
    out = {}
    for name, field in FIELDS.items():
        container, keys = _at(base, field.path)
        out[name] = float(container[keys[0]])
    return out


def defaults(source=""):
    return values(load_base(source))


def check(changes):
    """{field: number} of {field: number or text}, refusing what cannot be a noise."""
    out = {}
    for name, value in dict(changes).items():
        if name not in FIELDS:
            raise ValueError(f"unknown noise setting {name}, use {', '.join(FIELDS)}")
        field = FIELDS[name]
        try:
            number = float(value)
        except (TypeError, ValueError):
            raise ValueError(f"{field.label}: {value!r} is not a number") from None
        if not math.isfinite(number) or number < 0 or (field.above_zero and number == 0):
            least = "above 0" if field.above_zero else "0 or more"
            raise ValueError(f"{field.label} must be {least}, got {value}")
        out[name] = number
    return out


def parse(assignments):
    """{field: number} of ["field=number", ...], as given on a command line."""
    pairs = [text.partition("=") for text in assignments]
    wrong = [name + sep + value for name, sep, value in pairs if not sep]
    if wrong:
        raise ValueError(f"expected name=value, got {', '.join(wrong)}")
    return check({name: value for name, _, value in pairs})


def write(path, changes=(), source=""):
    """Write the base file (`source`, or the one of the package) with the changes to `path`."""
    base = load_base(source)
    for name, number in check(changes).items():
        container, keys = _at(base, FIELDS[name].path)
        for key in keys:
            container[key] = number
    path = Path(path).resolve()
    path.write_text(yaml.safe_dump(base, sort_keys=False))
    return str(path)
