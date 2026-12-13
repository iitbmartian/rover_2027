"""Turn a settings file into the parameters of a robot_localization filter (ekf_node or ukf_node).

The same builder serves every package that runs one of them, so what a source fuses, how Q and P0
are written and what the switches mean is defined once. The settings it works on are those of
base_settings.load_library_filter. It imports no ROS, so they can be checked without a system.
"""

import copy
import math

from rover_localization_base.base_settings import WHEEL_INPUTS, check_wheel_input

# the order of the 15 states of robot_localization, which every *_config list follows
STATE = [
    "x", "y", "z", "roll", "pitch", "yaw",
    "vx", "vy", "vz", "vroll", "vpitch", "vyaw",
    "ax", "ay", "az",
]  # fmt: skip
WHEELS = ("wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr")
# the switches of base_settings a filter reads
FILTER_SWITCHES = (
    "use_imu",
    "use_gps",
    "publish_tf",
    "wheel_chain",
    "high_rate",
    "use_sim_time",
    "wheel_input",
    "noisy_wheels",
)
# keys of a source that are not passed on to robot_localization as they are
SOURCE_OWN = ("topic", "noisy_topic", "fuse", "two_d_mode")


def flag(value):
    """True or False from a launch argument text or a YAML value, ValueError for anything else."""
    text = str(value).strip().lower()
    if text in ("true", "1"):
        return True
    if text in ("false", "0"):
        return False
    raise ValueError(f"expected true or false, got {value!r}")


def switches(settings, names, given=None, wheel_inputs=WHEEL_INPUTS):
    """The switches of the file, those given as launch arguments (text, '' for none) win.

    wheel_input is not a flag but a choice, individual_wheels or wheel_odometry. It only picks what
    the wheels give; use_imu and use_gps are the same in both. wheel_inputs are the choices allowed.
    """
    out = {}
    for name in names:
        value = settings["switches"][name]
        out[name] = (
            check_wheel_input(value, "switches.wheel_input", wheel_inputs)
            if name == "wheel_input"
            else flag(value)
        )
    for name, value in (given or {}).items():
        if name not in names:
            raise ValueError(f"unknown switch {name}")
        if str(value).strip() != "":
            if name == "wheel_input":
                out[name] = check_wheel_input(str(value).strip(), "wheel_input", wheel_inputs)
            else:
                out[name] = flag(value)
    return out


def gps_topic(settings, given=""):
    return given or settings["switches"].get("gps_topic", "/gps/fix")


def fuse_flags(names, where):
    """The 15 booleans of a robot_localization *_config for a list of state names."""
    unknown = [n for n in names if n not in STATE]
    if unknown:
        raise ValueError(f"{where}: unknown states {unknown}, use {STATE}")
    return [state in names for state in STATE]


def diagonal(values, where):
    """The 15 x 15 row-major matrix with these 15 values on its diagonal."""
    if len(values) != len(STATE):
        raise ValueError(
            f"{where} needs {len(STATE)} values in the order {STATE}, got {len(values)}"
        )
    if not all(isinstance(v, int | float) and math.isfinite(v) and v >= 0.0 for v in values):
        raise ValueError(f"{where} must be finite numbers, not negative")
    n = len(STATE)
    return [float(values[i]) if i == j else 0.0 for i in range(n) for j in range(n)]


def source_parameters(prefix, source, topic, queue_size=None):
    """odomN_*, or imu0_*, for one source of the filter."""
    where = f"sources.{prefix}"
    out = {prefix: topic, f"{prefix}_config": fuse_flags(source["fuse"], where)}
    for key, value in source.items():
        if key not in SOURCE_OWN:
            out[f"{prefix}_{key}"] = value
    if queue_size is not None:
        out[f"{prefix}_queue_size"] = queue_size
    return out


def wheel_odometry_topic(source, on):
    """The topic of the wheel odometry source: the drive stack's, or the noisy one with noise."""
    return source["noisy_topic"] if on["noisy_wheels"] else source["topic"]


def filter_parameters(settings, on, section="ekf"):
    """Parameters of the filter node from `section`. on is the result of switches()."""
    params = copy.deepcopy(settings[section])
    params["process_noise_covariance"] = diagonal(
        params.pop("process_noise_diagonal"), f"{section}.process_noise_diagonal"
    )
    params["initial_estimate_covariance"] = diagonal(
        params.pop("initial_estimate_diagonal"), f"{section}.initial_estimate_diagonal"
    )
    sources = settings["sources"]
    queue = settings["high_rate"]["queue_size"] if on["high_rate"] else None
    if on["wheel_input"] == "wheel_odometry":
        # the drive stack's body velocity is the one input
        body = sources["wheel_odometry"]
        params |= source_parameters("odom0", body, wheel_odometry_topic(body, on), queue)
    else:
        for i, wheel in enumerate(WHEELS):
            topic = f"{wheel}/odom_relayed"
            params |= source_parameters(f"odom{i}", sources["wheels"], topic, queue)
        body = sources["body_yaw"]
        params |= source_parameters("odom4", body, body["topic"], queue)
    if on["use_imu"]:
        imu = sources["imu"]
        params |= source_parameters("imu0", imu, imu["topic"], queue)
        params["two_d_mode"] = flag(imu["two_d_mode"])
    if on["use_gps"]:
        gps = sources["gps"]
        params |= source_parameters("odom5", gps, gps["topic"], queue)
    if on["high_rate"]:
        params["frequency"] = settings["high_rate"]["frequency"]
    params["publish_tf"] = on["publish_tf"]
    params["use_sim_time"] = on["use_sim_time"]
    return params


def own_filter_wheel_parameters(settings, on, params):
    """Put the wheel input of wheel_input into the flat parameters of a filter written here.

    With individual_wheels the `body_yaw` source gives the yaw rate next to the four wheels.
    With wheel_odometry it replaces the wheels as the body source, from the topic of
    `sources.wheel_odometry`, and gives vx, vy and the yaw rate. The node reads `wheel_input`
    and subscribes accordingly.
    """
    for key in [k for k in params if k.startswith("sources.wheel_odometry.")]:
        del params[key]
    if on["wheel_input"] == "wheel_odometry":
        source = settings["sources"]["wheel_odometry"]
        if "fuse" in source:  # a filter whose sources have a fixed meaning has none
            params["sources.body_yaw.fuse"] = ",".join(source["fuse"])
        params["sources.body_yaw.topic"] = wheel_odometry_topic(source, on)
        params["sources.body_yaw.default_variance"] = source["default_variance"]
    params["wheel_input"] = on["wheel_input"]
    return params


def navsat_parameters(settings, on):
    """(parameters of navsat_transform_node, the topic of its imu input)."""
    params = copy.deepcopy(settings["navsat"])
    imu_topic = params.pop("imu_topic")
    params["use_sim_time"] = on["use_sim_time"]
    return params, imu_topic
