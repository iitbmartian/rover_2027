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

from rover_localization_base.rl_settings import (
    FILTER_SECTIONS,
    FILTER_SWITCHES,
    filter_parameters,
    gps_topic,
    load_settings,
    switches,
)

BASE = "rover_localization_base"
ARGUMENTS = (
    ("config_file", "settings file, the package's config/localization.yaml when empty"),
    ("use_imu", "also fuse the IMU (roll, pitch, rates), which runs the filter in 3D"),
    ("use_gps", "also fuse GPS position through navsat_transform_node"),
    ("gps_topic", "sensor_msgs/NavSatFix topic, used with use_gps"),
    ("publish_tf", "publish odom -> base_footprint from the filter"),
    ("wheel_chain", "start the wheel chain, false when another filter already runs it"),
    ("noisy_wheels", "inject the filter test noise into the wheel readings"),
    ("high_rate", "use every wheel sample, for feedback faster than 100 Hz"),
    ("use_sim_time", "take time from /clock, true in a simulator"),
    ("odom_topic", "topic of the estimate, odometry/filtered when empty"),
)  # an empty value means the value in the settings file


def include(package, launch_file, **arguments):
    path = os.path.join(get_package_share_directory(package), "launch", launch_file)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path), launch_arguments=arguments.items()
    )


def filter_launch_description(package, executable, name, section):
    """The filter `executable` as node `name`, set by `section` of the package's settings file."""

    def nodes(context):
        def argument(key):
            return LaunchConfiguration(key).perform(context)

        path = argument("config_file") or os.path.join(
            get_package_share_directory(package), "config", "localization.yaml"
        )
        settings = load_settings(path, (*FILTER_SECTIONS, section), FILTER_SWITCHES)
        on = switches(settings, FILTER_SWITCHES, {k: argument(k) for k in FILTER_SWITCHES})
        text = {key: str(value).lower() for key, value in on.items()}
        odom_topic = argument("odom_topic")

        actions = [
            Node(
                package="robot_localization",
                executable=executable,
                name=name,
                parameters=[filter_parameters(settings, on, section)],
                remappings=[("odometry/filtered", odom_topic)] if odom_topic else [],
            )
        ]
        if on["wheel_chain"]:
            actions.append(
                include(
                    BASE,
                    "wheel_odometry.launch.py",
                    high_rate=text["high_rate"],
                    use_sim_time=text["use_sim_time"],
                    noisy_wheels=argument("noisy_wheels"),
                )
            )
        if on["use_gps"]:
            actions.append(
                include(
                    BASE,
                    "gps_fusion.launch.py",
                    config_file=path,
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
