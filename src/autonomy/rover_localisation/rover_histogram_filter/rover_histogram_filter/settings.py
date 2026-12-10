"""config/localization.yaml of rover_histogram_filter: the node parameters it gives, for launch.

No ROS here. The node (src/histogram_filter_node.cpp) declares its parameters with their defaults.
"""

from rover_localization_base.base_settings import load_base, load_own_filter
from rover_localization_base.rl_settings import own_filter_wheel_parameters

SECTIONS = ("filter", "grid", "velocity")  # of this package's own file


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
    settings = load_own_filter(path, SECTIONS, base_path, planar=False)
    sources = settings["sources"]
    for source in sources.values():
        source.pop("fuse", None)  # what a source gives this filter is fixed
        source.pop("two_d_mode", None)
    sources["imu"]["yaw_variance"] = float(load_base(base_path)["imu"]["orientation_variance"][2])
    return settings


def node_parameters(settings, on):
    """The flat parameters of the node. on is the result of switches()."""
    params = {
        "use_imu": on["use_imu"],
        "use_gps": on["use_gps"],
        "publish_tf": on["publish_tf"],
    }
    for section in ("filter", "grid", "velocity", "sources"):
        params |= flatten(settings[section], section)
    if on["high_rate"]:
        params["filter.rate"] = settings["high_rate"]["rate"]
    params["use_sim_time"] = on["use_sim_time"]
    return own_filter_wheel_parameters(settings, on, params)
