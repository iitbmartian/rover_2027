"""config/localization.yaml of rover_ukf_custom: its node parameters and the estimator they make.

No ROS here. The launch file builds the node's parameters with node_parameters(), the node declares
DEFAULTS and builds its Estimator with estimator_from().
"""

from rover_localization_base.base_settings import load_own_filter
from rover_localization_base.rl_settings import flag

from rover_ukf_custom.estimator import Estimator, build_sources

SECTIONS = ("filter",)  # of this package's own file
STATE_Q = [0.001, 0.001, 0.001, 0.001, 0.001, 0.001, 0.1, 0.1, 0.05, 0.05, 0.05, 0.05]
DEFAULTS = {
    "use_imu": False,
    "use_gps": False,
    "publish_tf": True,
    "filter.rate": 50.0,  # Hz
    "filter.odom_frame": "odom",
    "filter.child_frame": "base_footprint",
    "filter.two_d_mode": True,
    "filter.process_noise_diagonal": STATE_Q,  # per second
    "filter.initial_estimate_diagonal": [1e-9] * 3 + [0.1, 0.1] + [1e-9] * 7,
    "filter.gate_probability": 0.9999,
    "filter.max_covariance_trace": 1e6,
    "filter.alpha": 1.0,
    "filter.beta": 2.0,
    "filter.kappa": 0.0,
    "filter.report_period": 0.5,  # s
    "sources.wheels.fuse": "vx,vy,vz",
    "sources.wheels.default_variance": 0.01,
    "sources.body_yaw.topic": "wheel_odom/body",
    "sources.body_yaw.fuse": "vyaw",
    "sources.body_yaw.default_variance": 0.01,
    "sources.imu.topic": "imu_relay",
    "sources.imu.fuse": "roll,pitch,vroll,vpitch,vyaw",
    "sources.imu.default_variance": 0.01,
    "sources.gps.topic": "odometry/gps",
    "sources.gps.fuse": "x,y",
    "sources.gps.default_variance": 1.0,
}


def flatten(section, prefix):
    out = {}
    for key, value in section.items():
        if isinstance(value, dict):
            out |= flatten(value, f"{prefix}.{key}")
        else:
            out[f"{prefix}.{key}"] = value
    return out


def load(path, base_path=""):
    """This package's file merged with the base file."""
    return load_own_filter(path, SECTIONS, base_path)


def node_parameters(settings, on):
    """The flat parameters of the ukf_custom node. on is the result of switches()."""
    params = {"use_imu": on["use_imu"], "use_gps": on["use_gps"], "publish_tf": on["publish_tf"]}
    for section in ("filter", "sources"):
        params |= flatten(settings[section], section)
    if on["high_rate"]:
        params["filter.rate"] = settings["high_rate"]["rate"]
    if on["use_imu"]:
        params["filter.two_d_mode"] = flag(params["sources.imu.two_d_mode"])
    params.pop("sources.imu.two_d_mode", None)
    # a list of names goes as one text: ROS reads a bare y in a list as a boolean
    for key, value in params.items():
        if key.endswith(".fuse"):
            params[key] = ",".join(value)
    params["use_sim_time"] = on["use_sim_time"]
    return params


def estimator_from(p):
    """The Estimator for the parameters `p` of the node (names as in DEFAULTS)."""

    def source(name):
        return p[f"sources.{name}.fuse"].split(","), p[f"sources.{name}.default_variance"]

    sources = build_sources(
        source("wheels"),
        source("body_yaw"),
        source("imu") if p["use_imu"] else None,
        source("gps") if p["use_gps"] else None,
    )
    return Estimator(
        sources,
        p["filter.process_noise_diagonal"],
        p["filter.initial_estimate_diagonal"],
        planar=p["filter.two_d_mode"],
        gate_probability=p["filter.gate_probability"],
        max_trace=p["filter.max_covariance_trace"],
        alpha=p["filter.alpha"],
        beta=p["filter.beta"],
        kappa=p["filter.kappa"],
    )
