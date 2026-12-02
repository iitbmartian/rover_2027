"""The robot_localization filter and the GPS conversion, on top of the shared wheel chain.

The settings are config/localization.yaml, an argument given here wins over the file. The wheel
chain is started from rover_localization_base with its own settings, noisy_wheels is passed on.

ros2 launch rover_ekf ekf.launch.py use_imu:=true use_sim_time:=true    # against the simulator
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

PKG = "rover_ekf"
BASE = "rover_localization_base"
ARGUMENTS = (
    ("config_file", "", "settings file, the package's config/localization.yaml when empty"),
    ("use_imu", "", "also fuse the IMU (roll, pitch, rates), which runs the filter in 3D"),
    ("use_gps", "", "also fuse GPS position through navsat_transform_node"),
    ("gps_topic", "", "sensor_msgs/NavSatFix topic, used with use_gps"),
    ("publish_tf", "", "publish odom -> base_footprint from the filter"),
    ("noisy_wheels", "", "inject the filter test noise into the wheel readings"),
    ("high_rate", "", "use every wheel sample, for feedback faster than 100 Hz"),
    ("use_sim_time", "", "take time from /clock, true in a simulator"),
)  # an empty value means the value in the settings file
SECTIONS = (*FILTER_SECTIONS, "ekf")


def include(package, launch_file, **arguments):
    path = os.path.join(get_package_share_directory(package), "launch", launch_file)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path), launch_arguments=arguments.items()
    )


def nodes(context):
    path = LaunchConfiguration("config_file").perform(context) or os.path.join(
        get_package_share_directory(PKG), "config", "localization.yaml"
    )
    settings = load_settings(path, SECTIONS, FILTER_SWITCHES)
    given = {n: LaunchConfiguration(n).perform(context) for n in FILTER_SWITCHES}
    on = switches(settings, FILTER_SWITCHES, given)
    text = {name: str(value).lower() for name, value in on.items()}

    actions = [
        Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            parameters=[filter_parameters(settings, on, "ekf")],
        ),
        include(
            BASE,
            "wheel_odometry.launch.py",
            high_rate=text["high_rate"],
            use_sim_time=text["use_sim_time"],
            noisy_wheels=LaunchConfiguration("noisy_wheels").perform(context),
        ),
    ]
    if on["use_gps"]:
        actions.append(
            include(
                PKG,
                "gps_fusion.launch.py",
                config_file=path,
                gps_topic=gps_topic(settings, LaunchConfiguration("gps_topic").perform(context)),
                use_sim_time=text["use_sim_time"],
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            *(
                DeclareLaunchArgument(name, default_value=default, description=text)
                for name, default, text in ARGUMENTS
            ),
            OpaqueFunction(function=nodes),
        ]
    )
