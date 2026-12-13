"""The launch description of a robot_localization filter on top of the wheel chain.

rover_ekf and rover_ukf differ only in the executable and the section of their settings file, so the
launch files of both are one call of filter_launch_description.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from rover_localization_base.base_settings import load_library_filter
from rover_localization_base.rl_settings import (
    FILTER_SWITCHES,
    filter_parameters,
    gps_topic,
    switches,
)

BASE = "rover_localization_base"
ARGUMENTS = (
    ("config_file", "the filter's own settings, its config/localization.yaml when empty"),
    ("base_config_file", "sensor and shared settings, localization_base.yaml when empty"),
    (
        "wheel_input",
        "individual_wheels, or wheel_odometry: mobility/wheel_odom instead of the wheels",
    ),
    ("use_imu", "also fuse the IMU (roll, pitch, rates), which runs the filter in 3D"),
    ("use_gps", "also fuse GPS position through navsat_transform_node"),
    ("gps_topic", "sensor_msgs/NavSatFix topic, used with use_gps"),
    ("gps_conversion", "with use_gps, start the GPS conversion, false when another filter runs it"),
    ("publish_tf", "publish odom -> base_footprint from the filter"),
    ("wheel_chain", "start the wheel chain, false when another filter already runs it"),
    ("noisy_wheels", "inject the filter test noise into the wheel readings"),
    ("name_suffix", "added to the node name, so that two copies of a filter can run together"),
    ("high_rate", "use every wheel sample, for feedback faster than 100 Hz"),
    ("use_sim_time", "take time from /clock, true in a simulator"),
    ("odom_topic", "topic of the estimate, odometry/filtered when empty"),
)  # an empty value means the value in the settings file


def flag(name, value, default):
    """A launch argument that only the launch file knows: true or false, empty gives the default."""
    text = value.strip().lower()
    if not text:
        return default
    if text not in ("true", "false", "1", "0"):
        raise ValueError(f"{name} must be true or false, got {value!r}")
    return text in ("true", "1")


def include(package, launch_file, **arguments):
    path = os.path.join(get_package_share_directory(package), "launch", launch_file)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path), launch_arguments=arguments.items()
    )


def robot_localization_node(executable, name, section):
    """The factory of the launch action of a robot_localization filter."""

    def make(settings, on, odom_topic, suffix=""):
        return Node(
            package="robot_localization",
            executable=executable,
            name=name + suffix,
            parameters=[filter_parameters(settings, on, section)],
            remappings=[("odometry/filtered", odom_topic)] if odom_topic else [],
        )

    return make


def robot_localization_launch(package, executable, name, section):
    """The launch description of a robot_localization filter of `package`, set by its `section`."""
    return filter_launch_description(
        package,
        robot_localization_node(executable, name, section),
        lambda path, base: load_library_filter(path, section, base),
    )


def filter_launch_description(package, make_node, load):
    """A filter, the wheel chain and, with use_gps, the GPS conversion.

    make_node(settings, on, odom_topic, suffix) returns the launch action of the filter, named
    with the suffix added. load(path,
    base_path) returns the settings: the package's config/localization.yaml merged with
    config/localization_base.yaml.
    """

    def nodes(context):
        def argument(key):
            return LaunchConfiguration(key).perform(context)

        path = argument("config_file") or os.path.join(
            get_package_share_directory(package), "config", "localization.yaml"
        )
        base = argument("base_config_file")
        settings = load(path, base)
        on = switches(settings, FILTER_SWITCHES, {k: argument(k) for k in FILTER_SWITCHES})
        text = {key: str(value).lower() for key, value in on.items()}
        odom_topic = argument("odom_topic")

        actions = [make_node(settings, on, odom_topic, argument("name_suffix"))]
        if on["wheel_chain"]:
            actions.append(
                include(
                    BASE,
                    "wheel_odometry.launch.py",
                    high_rate=text["high_rate"],
                    use_sim_time=text["use_sim_time"],
                    wheel_input=on["wheel_input"],
                    noisy_wheels=text["noisy_wheels"],
                    base_config_file=base,
                )
            )
        if on["use_gps"] and flag("gps_conversion", argument("gps_conversion"), True):
            actions.append(
                include(
                    BASE,
                    "gps_fusion.launch.py",
                    base_config_file=base,
                    gps_topic=gps_topic(settings, argument("gps_topic")),
                    odom_topic=odom_topic,
                    use_sim_time=text["use_sim_time"],
                )
            )
        return actions

    return LaunchDescription(
        [
            *(DeclareLaunchArgument(key, default_value="", description=d) for key, d in ARGUMENTS),
            OpaqueFunction(function=nodes),
        ]
    )
