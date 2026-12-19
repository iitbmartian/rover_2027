"""config/localization_base.yaml, everything about the sensors and what the filters share, and its
merge with the own file of a filter. No ROS here.

A filter's file may not repeat a key of the base file: it is refused by name. The merged settings
have the sections the builders of the parameters work on: switches, sources, navsat, high_rate and
the filter's own.
"""

import copy
import os

import yaml

FILE_NAME = "localization_base.yaml"
SECTIONS = (
    "switches",
    "frames",
    "sensors",
    "imu",
    "gps",
    "high_rate",
    "navsat",
    "steer_wheel_splitter",
    "wheels",
)
SWITCHES = (
    "use_imu",
    "use_gps",
    "publish_tf",
    "wheel_chain",
    "noisy_wheels",
    "high_rate",
    "use_sim_time",
    "wheel_input",
)
SOURCES = ("wheels", "body_yaw", "wheel_odometry", "imu", "gps")
# what the base file gives a filter, and so may not be written in the filter's file
SHARED_SECTIONS = ("switches", "frames", "sensors", "imu", "gps", "navsat", "sources")
SHARED_KEYS = ("odom_frame", "child_frame", "base_link_frame", "world_frame", "two_d_mode")
SHARED_SOURCE_KEYS = (
    "topic", "noisy_topic", "fuse", "default_variance", "two_d_mode", "yaw_variance",
)  # fmt: skip


def default_base_path():
    from ament_index_python.packages import get_package_share_directory

    return os.path.join(get_package_share_directory("rover_localization_base"), "config", FILE_NAME)


def read(path):
    try:
        with open(path) as f:
            settings = yaml.safe_load(f)
    except (OSError, yaml.YAMLError) as why:
        raise ValueError(f"cannot read the settings {path}: {why!r}") from why
    if not isinstance(settings, dict):
        raise ValueError(f"{path} must hold a mapping of sections")
    return settings


def require(settings, path, sections):
    missing = [s for s in sections if not isinstance(settings.get(s), dict)]
    if missing:
        raise ValueError(f"{path} lacks the sections {missing}")


def load_base(path=""):
    """The base file as a dict, checked. An empty path means the one of the package."""
    path = path or default_base_path()
    settings = read(path)
    require(settings, path, SECTIONS)
    absent = [s for s in (*SWITCHES, "gps_topic") if s not in settings["switches"]]
    if absent:
        raise ValueError(f"{path}: switches lacks {absent}")
    check_wheel_input(settings["switches"]["wheel_input"], f"{path}: switches.wheel_input")
    for section, keys in (("gps", ("horizontal_stddev", "vertical_stddev", "variance_floor")),):
        for key in keys:
            _not_negative(settings[section].get(key), f"{section}.{key}")
    return settings


WHEEL_INPUTS = ("individual_wheels", "wheel_odometry")
# what the wheel chain can serve: "both" starts what each of the two inputs needs, once, for a run
# that compares filters of both on the same data. A filter takes one of WHEEL_INPUTS.
CHAIN_INPUTS = (*WHEEL_INPUTS, "both")


def check_wheel_input(value, where, allowed=WHEEL_INPUTS):
    """The wheel input mode: individual_wheels or wheel_odometry, ValueError for anything else."""
    if value not in allowed:
        raise ValueError(f"{where} must be one of {list(allowed)}, got {value!r}")
    return value


def _not_negative(value, where):
    if not isinstance(value, int | float) or not 0.0 <= value < float("inf"):
        raise ValueError(f"{where} must be a finite number, not negative, got {value!r}")


def gps_variances(base):
    """(horizontal, vertical) variance of a fix without one, m^2."""
    gps = base["gps"]
    return tuple(
        float(gps["variance_floor"] + gps[f"{axis}_stddev"] ** 2)
        for axis in ("horizontal", "vertical")
    )


def imu_variances(base):
    """The three lists of variances the filters are told in place of the IMU's."""
    imu = base["imu"]
    out = {"orientation_variance": [float(v) for v in imu["orientation_variance"]]}
    for kind, noise in (
        ("angular_velocity", "gyro_noise_stddev"),
        ("linear_acceleration", "accel_noise_stddev"),
    ):
        _not_negative(imu[noise], f"imu.{noise}")
        out[f"{kind}_variance"] = [
            float(v + imu[noise] ** 2) for v in imu[f"{kind}_variance_floor"]
        ]
    return out


def simulator_noise(base):
    """The arguments of the robot description that set the noise of the simulated sensors."""
    gps, imu = base["gps"], base["imu"]
    return {
        "gps_horizontal_stddev": float(gps["horizontal_stddev"]),
        "gps_vertical_stddev": float(gps["vertical_stddev"]),
        **{
            f"imu_{key}": float(imu[key])
            for key in (
                "gyro_noise_stddev",
                "gyro_bias_mean",
                "gyro_bias_stddev",
                "accel_noise_stddev",
                "accel_bias_mean",
                "accel_bias_stddev",
            )
        },
    }


def _own_file(path, sections):
    """A filter's file: exactly its sections, and nothing that belongs to the base file."""
    settings = read(path)
    shared = [s for s in SHARED_SECTIONS if s in settings]
    unknown = sorted(set(settings) - set(sections) - {"source_options"} - set(shared))
    for name in sections:
        keys = settings.get(name)
        if isinstance(keys, dict):
            shared += [f"{name}.{k}" for k in SHARED_KEYS if k in keys]
    options = settings.get("source_options", {})
    for source, keys in options.items():
        if source not in SOURCES:
            unknown.append(f"source_options.{source}")
        shared += [f"source_options.{source}.{k}" for k in SHARED_SOURCE_KEYS if k in keys]
    if shared:
        raise ValueError(f"{path}: {shared} belong in {FILE_NAME}, not here")
    if unknown:
        raise ValueError(f"{path}: unknown entries {unknown}")
    require(settings, path, sections)
    return settings


def _merged(own, base):
    """The sections every filter gets from the base file, its own options added to the sources."""
    options = own.pop("source_options", {})
    sources = {}
    for name in SOURCES:
        source = copy.deepcopy(base["sensors"][name]) | copy.deepcopy(options.get(name, {}))
        sources[name] = source
    sources["imu"]["two_d_mode"] = base["sensors"]["two_d_mode"]["with_imu"]
    navsat = copy.deepcopy(base["navsat"]) | {"imu_topic": base["sensors"]["imu"]["topic"]}
    return own | {
        "switches": copy.deepcopy(base["switches"]),
        "sources": sources,
        "navsat": navsat,
    }


def load_library_filter(path, section, base_path=""):
    """The merged settings of a filter of robot_localization, whose own section is `section`."""
    base = load_base(base_path)
    settings = _merged(_own_file(path, (section, "high_rate")), base)
    for source in settings["sources"].values():
        source.pop("default_variance", None)
    settings[section] |= {
        "two_d_mode": base["sensors"]["two_d_mode"]["without_imu"],
        "odom_frame": base["frames"]["odom"],
        "world_frame": base["frames"]["odom"],
        "base_link_frame": base["frames"]["base"],
    }
    return settings


def load_own_filter(path, sections, base_path="", planar=True):
    """The merged settings of a filter written here, whose own sections are `sections`."""
    base = load_base(base_path)
    settings = _merged(_own_file(path, (*sections, "high_rate")), base)
    settings["filter"] |= {
        "odom_frame": base["frames"]["odom"],
        "child_frame": base["frames"]["base"],
    }
    if planar:  # a filter with a state of its own for height and tilt
        settings["filter"]["two_d_mode"] = base["sensors"]["two_d_mode"]["without_imu"]
    sources = settings["sources"]
    sources["imu"]["default_variance"] = imu_variances(base)["angular_velocity_variance"][0]
    sources["gps"]["default_variance"] = gps_variances(base)[0]
    return settings
