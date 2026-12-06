"""The parameters of the wheel chain and of the GPS relay, from config/localization_base.yaml.

Every localization filter runs the same chain. It imports no ROS.
"""

import copy

from rover_localization_base.base_settings import gps_variances, imu_variances, load_base
from rover_localization_base.rl_settings import WHEELS, switches

SWITCHES = ("noisy_wheels", "high_rate", "use_sim_time")


def load_wheel_settings(path=""):
    return load_base(path)


def wheel_switches(settings, given=None):
    return switches(settings, SWITCHES, given)


def gps_relay_parameters(settings):
    """The parameters of the GPS relay, which gps_fusion.launch.py starts."""
    horizontal, vertical = gps_variances(settings)
    return {
        "horizontal_variance": horizontal,
        "vertical_variance": vertical,
        "origin_fixes": int(settings["gps"]["origin_fixes"]),
    }


def node_parameters(settings, on):
    """{node name: parameters} of the wheel chain nodes. on is the result of wheel_switches()."""
    odom, base = settings["frames"]["odom"], settings["frames"]["base"]
    out = {
        "covariance_relay": {"imu_topic": settings["imu"]["topic"], **imu_variances(settings)},
        "steer_wheel_splitter": copy.deepcopy(settings["steer_wheel_splitter"])
        | {"frame_id": base},
        "wheel_body_velocity": copy.deepcopy(settings["wheel_body_velocity"])
        | {"child_frame_id": base, "odom_frame": odom},
    }
    if on["high_rate"]:
        out["steer_wheel_splitter"]["min_dt"] = settings["high_rate"]["min_dt"]
    # the relays only copy stamps, so they do not need the 1 kHz /clock of a simulator
    out["wheel_body_velocity"]["use_sim_time"] = on["use_sim_time"]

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
