"""Read config/wheel_odometry.yaml into the parameters of the wheel chain nodes.

Every localization filter runs the same chain, so its settings are in one file. It imports no ROS.
"""

import copy

from rover_localization_base.rl_settings import WHEELS, load_settings, switches

SECTIONS = (
    "switches",
    "high_rate",
    "covariance_relay",
    "gps_relay",
    "steer_wheel_splitter",
    "wheel_body_velocity",
    "wheels",
)
SWITCHES = ("noisy_wheels", "high_rate", "use_sim_time")


def load_wheel_settings(path):
    return load_settings(path, SECTIONS, SWITCHES)


def wheel_switches(settings, given=None):
    return switches(settings, SWITCHES, given)


def gps_relay_parameters(settings):
    """The parameters of the GPS relay, which gps_fusion.launch.py starts."""
    return copy.deepcopy(settings["gps_relay"])


def node_parameters(settings, on):
    """{node name: parameters} of the wheel chain nodes. on is the result of wheel_switches()."""
    out = {
        name: copy.deepcopy(settings[name])
        for name in ("covariance_relay", "steer_wheel_splitter", "wheel_body_velocity")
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
    if on["noisy_wheels"]:
        common |= copy.deepcopy(wheels["noise"])
    for wheel in WHEELS:
        out[wheel] = {"wheel": wheel} | common | copy.deepcopy(wheels["per_wheel"].get(wheel, {}))
    return out
