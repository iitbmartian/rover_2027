"""Read config/localization.yaml and turn it into the parameters of every node of the launch.

The file is the one place to tune the localization. The launch files only start the nodes, with what
this module returns. It imports no ROS, so the file can be checked without a running system.
"""

import copy
import math

import yaml

# the order of the 15 states of robot_localization, which every *_config list follows
STATE = (
    ["x", "y", "z", "roll", "pitch", "yaw"]
    + ["vx", "vy", "vz", "vroll", "vpitch", "vyaw"]
    + ["ax", "ay", "az"]
)
WHEELS = ("wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr")
SWITCHES = ("use_imu", "use_gps", "publish_tf", "noisy_wheels", "high_rate", "use_sim_time")
SECTIONS = (
    "switches",
    "ekf",
    "sources",
    "high_rate",
    "navsat",
    "covariance_relay",
    "steer_wheel_splitter",
    "wheel_body_velocity",
    "wheels",
)
# keys of a source that are not passed on to robot_localization as they are
SOURCE_OWN = ("topic", "fuse", "two_d_mode")


def load_settings(path):
    """The file as a dict, checked for the sections and switches that are needed."""
    try:
        with open(path) as f:
            settings = yaml.safe_load(f)
    except (OSError, yaml.YAMLError) as why:
        raise ValueError(f"cannot read the localization settings {path}: {why!r}") from why
    if not isinstance(settings, dict):
        raise ValueError(f"{path} must hold a mapping of sections")
    missing = [s for s in SECTIONS if not isinstance(settings.get(s), dict)]
    if missing:
        raise ValueError(f"{path} lacks the sections {missing}")
    absent = [s for s in SWITCHES if s not in settings["switches"]]
    if absent:
        raise ValueError(f"{path}: switches lacks {absent}")
    return settings


def flag(value):
    """True or False from a launch argument text or a YAML value, ValueError for anything else."""
    text = str(value).strip().lower()
    if text in ("true", "1"):
        return True
    if text in ("false", "0"):
        return False
    raise ValueError(f"expected true or false, got {value!r}")


def switches(settings, given=None):
    """The switches of the file, those given as launch arguments (text, '' for none) win."""
    out = {name: flag(settings["switches"][name]) for name in SWITCHES}
    for name, value in (given or {}).items():
        if name not in SWITCHES:
            raise ValueError(f"unknown switch {name}")
        if str(value).strip() != "":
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
    if not all(isinstance(v, (int, float)) and math.isfinite(v) and v >= 0.0 for v in values):
        raise ValueError(f"{where} must be finite numbers, not negative")
    n = len(STATE)
    return [float(values[i]) if i == j else 0.0 for i in range(n) for j in range(n)]


def source_parameters(prefix, source, topic, queue_size=None):
    """odomN_*, or imu0_*, for one source of the filter."""
    where = f"sources.{prefix}"
    out = {
        prefix: topic,
        f"{prefix}_config": fuse_flags(source["fuse"], where),
    }
    for key, value in source.items():
        if key not in SOURCE_OWN:
            out[f"{prefix}_{key}"] = value
    if queue_size is not None:
        out[f"{prefix}_queue_size"] = queue_size
    return out


def ekf_parameters(settings, on):
    """Parameters of ekf_filter_node. on is the result of switches()."""
    params = copy.deepcopy(settings["ekf"])
    params["process_noise_covariance"] = diagonal(
        params.pop("process_noise_diagonal"), "ekf.process_noise_diagonal"
    )
    params["initial_estimate_covariance"] = diagonal(
        params.pop("initial_estimate_diagonal"), "ekf.initial_estimate_diagonal"
    )
    sources = settings["sources"]
    queue = settings["high_rate"]["queue_size"] if on["high_rate"] else None
    for i in range(len(WHEELS)):
        topic = f"{WHEELS[i]}/odom_relayed"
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


def navsat_parameters(settings, on):
    """(parameters of navsat_transform_node, the topic of its imu input)."""
    params = copy.deepcopy(settings["navsat"])
    imu_topic = params.pop("imu_topic")
    params["use_sim_time"] = on["use_sim_time"]
    return params, imu_topic


def node_parameters(settings, on):
    """{node name: parameters} of the nodes of this package."""
    out = {
        name: copy.deepcopy(settings[name])
        for name in ("covariance_relay", "steer_wheel_splitter", "wheel_body_velocity")
    }
    if on["high_rate"]:
        out["steer_wheel_splitter"]["min_dt"] = settings["high_rate"]["min_dt"]
    # the relays only copy stamps, so they do not need the 1 kHz /clock of a simulator
    out["wheel_body_velocity"]["use_sim_time"] = on["use_sim_time"]

    wheels = settings["wheels"]
    common = {k: copy.deepcopy(v) for k, v in wheels.items() if k not in ("noise", "per_wheel")}
    if on["noisy_wheels"]:
        common |= copy.deepcopy(wheels["noise"])
    for wheel in WHEELS:
        out[wheel] = {"wheel": wheel} | common | copy.deepcopy(wheels["per_wheel"].get(wheel, {}))
    unknown = sorted(set(wheels["per_wheel"]) - set(WHEELS))
    if unknown:
        raise ValueError(f"wheels.per_wheel: unknown wheels {unknown}, use {list(WHEELS)}")
    return out
