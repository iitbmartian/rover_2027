"""Wheel odometry, IMU relay and the robot_localization filter. Needs a running robot or simulator.

Every setting is in config/localization.yaml. An argument given here wins over the file.

ros2 launch rover_ekf ekf.launch.py use_imu:=true use_sim_time:=true    # against the simulator
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rover_ekf.settings import (
    SWITCHES,
    ekf_parameters,
    gps_topic,
    load_settings,
    node_parameters,
    switches,
)

PKG = "rover_ekf"
WHEELS = ("wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr")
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
FILE = os.path.join("config", "localization.yaml")


def settings_path(context):
    given = LaunchConfiguration("config_file").perform(context)
    return given or os.path.join(get_package_share_directory(PKG), FILE)


def nodes(context):
    path = settings_path(context)
    settings = load_settings(path)
    on = switches(settings, {n: LaunchConfiguration(n).perform(context) for n in SWITCHES})
    nodes_params = node_parameters(settings, on)

    def own(executable, name):
        return Node(
            package=PKG,
            executable=executable,
            name=name,
            output="screen",
            parameters=[nodes_params[name]],
        )

    actions = [
        Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            parameters=[ekf_parameters(settings, on)],
        ),
        own("covariance_relay", "covariance_relay"),
        own("steer_wheel_splitter", "steer_wheel_splitter"),
        own("wheel_body_velocity", "wheel_body_velocity"),
        *(own("steer_wheel_relay", wheel) for wheel in WHEELS),
    ]
    if on["use_gps"]:
        topic = gps_topic(settings, LaunchConfiguration("gps_topic").perform(context))
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(get_package_share_directory(PKG), "launch", "gps_fusion.launch.py")
                ),
                launch_arguments={
                    "config_file": path,
                    "gps_topic": topic,
                    "use_sim_time": str(on["use_sim_time"]).lower(),
                }.items(),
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
