"""config/localization.yaml of rover_aekf_paper: the node parameters it gives, for the launch file.

No ROS here. The node (src/aekf_paper_node.cpp) declares its parameters with their defaults.
"""

from rover_localization_base.base_settings import load_own_filter
from rover_localization_base.rl_settings import flag, own_filter_wheel_parameters

SECTIONS = ("filter", "adaptation")  # of this package's own file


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
    """The flat parameters of the aekf node. on is the result of switches()."""
    params = {"use_imu": on["use_imu"], "use_gps": on["use_gps"], "publish_tf": on["publish_tf"]}
    for section in ("filter", "sources", "adaptation"):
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
    return own_filter_wheel_parameters(settings, on, params)
