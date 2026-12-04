"""config/localization.yaml of rover_histogram_filter: its node parameters and the filter they make.

No ROS here. The launch file builds the node's parameters with node_parameters(), the node declares
DEFAULTS and builds its Localizer with estimator.localizer_from().
"""

import dataclasses

from rover_localization_base.rl_settings import FILTER_SWITCHES, load_settings

from rover_histogram_filter.grid import GridSettings

SECTIONS = ("switches", "filter", "grid", "velocity", "sources", "high_rate", "navsat")
DEFAULTS = {
    "use_imu": False,
    "use_gps": False,
    "publish_tf": True,
    "filter.rate": 20.0,  # Hz
    "filter.odom_frame": "odom",
    "filter.child_frame": "base_footprint",
    "filter.report_period": 0.5,  # s
    "filter.publish_grid": False,  # the belief as an OccupancyGrid, for RViz
    "filter.grid_period": 1.0,  # s between the debug grids
    **{f"grid.{f.name}": f.default for f in dataclasses.fields(GridSettings)},
    "velocity.sensor_timeout": 0.5,  # s
    "velocity.variance_floor": 1e-4,  # (m/s)^2
    "velocity.smoothing_time": 0.5,  # s
    "velocity.max_dt": 0.5,  # s
    "sources.wheels.default_variance": 0.01,
    "sources.body_yaw.topic": "wheel_odom/body",
    "sources.body_yaw.default_variance": 0.01,
    "sources.imu.topic": "imu_relay",
    "sources.imu.default_variance": 0.01,
    "sources.imu.yaw_absolute": False,
    "sources.imu.yaw_variance": 0.05,
    "sources.gps.topic": "odometry/gps",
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


def load(path):
    return load_settings(path, SECTIONS, FILTER_SWITCHES)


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
    return params
