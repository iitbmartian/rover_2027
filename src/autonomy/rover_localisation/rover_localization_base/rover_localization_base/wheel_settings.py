"""The parameters of the wheel chain and of the GPS relay, from config/localization_base.yaml.

Every localization filter runs the same chain. It imports no ROS.
"""

import copy

from rover_localization_base.base_settings import (
    CHAIN_INPUTS,
    gps_variances,
    imu_variances,
    load_base,
)
from rover_localization_base.rl_settings import WHEELS, switches

SWITCHES = ("noisy_wheels", "high_rate", "use_sim_time", "wheel_input")


def load_wheel_settings(path=""):
    return load_base(path)


def wheel_switches(settings, given=None):
    return switches(settings, SWITCHES, given, CHAIN_INPUTS)


def gps_relay_parameters(settings):
    """The parameters of the GPS relay, which gps_fusion.launch.py starts."""
    horizontal, vertical = gps_variances(settings)
    return {
        "horizontal_variance": horizontal,
        "vertical_variance": vertical,
        "origin_fixes": int(settings["gps"]["origin_fixes"]),
    }


def noisy_odometry_parameters(settings, odom, base):
    """Parameters of noisy_wheel_odometry: the noise of wheels.noise and the variance floor."""
    source = settings["sensors"]["wheel_odometry"]
    floor = float(source["default_variance"])
    return copy.deepcopy(settings["wheels"]["noise"]) | {
        "variance_floor": [floor, floor, floor],
        "odom_frame": odom,
        "child_frame_id": base,
        "topic": source["noisy_topic"],
    }


def node_parameters(settings, on):
    """{node name: parameters} of the wheel chain nodes. on is the result of wheel_switches().

    With wheel_input wheel_odometry the wheels need no relays: the filters read mobility/wheel_odom,
    so only the IMU relay is left (and, with noisy_wheels, the node that adds the noise to it).
    With "both" it is all of these once, for filters of both inputs on the same data.
    """
    odom, base = settings["frames"]["odom"], settings["frames"]["base"]
    out = {
        "covariance_relay": {"imu_topic": settings["imu"]["topic"], **imu_variances(settings)},
    }
    if on["wheel_input"] in ("wheel_odometry", "both") and on["noisy_wheels"]:
        out["noisy_wheel_odometry"] = noisy_odometry_parameters(settings, odom, base)
    if on["wheel_input"] == "wheel_odometry":
        return out
    out["steer_wheel_splitter"] = copy.deepcopy(settings["steer_wheel_splitter"]) | {
        "frame_id": base
    }
    if on["high_rate"]:
        out["steer_wheel_splitter"]["min_dt"] = settings["high_rate"]["min_dt"]
    wheels = settings["wheels"]
    unknown = sorted(set(wheels["per_wheel"]) - set(WHEELS))
    if unknown:
        raise ValueError(f"wheels.per_wheel: unknown wheels {unknown}, use {list(WHEELS)}")
    common = {k: copy.deepcopy(v) for k, v in wheels.items() if k not in ("noise", "per_wheel")}
    common |= {"odom_frame": odom, "child_frame_id": base}
    if on["noisy_wheels"]:
        common |= copy.deepcopy(wheels["noise"])
    for wheel in WHEELS:
        out[wheel] = {"wheel": wheel} | common | copy.deepcopy(wheels["per_wheel"].get(wheel, {}))
    return out
