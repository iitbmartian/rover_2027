"""Wheel odometry, IMU relay and the robot_localization filter. Needs a running robot or simulator.

ros2 launch rover_ekf ekf.launch.py use_imu:=true use_sim_time:=true    # against the simulator
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

PKG = "rover_ekf"
WHEELS = ("wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr")
ARGUMENTS = (
    ("publish_tf", "true", "publish odom -> base_footprint from the filter"),
    ("use_imu", "false", "also fuse the IMU (roll, pitch, rates), which runs the filter in 3D"),
    ("noisy_wheels", "false", "inject the filter test noise into the wheel readings"),
    ("use_gps", "false", "also fuse GPS position through navsat_transform_node"),
    ("gps_topic", "/gps/fix", "sensor_msgs/NavSatFix topic, used with use_gps"),
    ("high_rate", "false", "use every wheel sample, for feedback faster than 100 Hz"),
    ("use_sim_time", "false", "take time from /clock, true in a simulator"),
)


def nodes(context):
    share = get_package_share_directory(PKG)

    def config(name):
        return os.path.join(share, "config", name)

    def on(argument):
        return LaunchConfiguration(argument).perform(context).lower() in ("true", "1")

    sim_time = {
        "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    }

    def own(executable, name, *files, uses_clock=False):
        # The relays only copy the stamps of what they receive. Without simulated time they do
        # not process the 1 kHz /clock, which saves a large part of a processor core each.
        return Node(
            package=PKG,
            executable=executable,
            name=name,
            output="screen",
            parameters=[
                config("wheel_odometry.yaml"),
                *files,
                *fast,
                *([sim_time] if uses_clock else []),
            ],
        )

    fast = [config("high_rate.yaml")] if on("high_rate") else []
    wheel_files = [config("steer_wheels.yaml")]
    if on("noisy_wheels"):
        wheel_files.append(config("steer_wheels_noisy.yaml"))

    filter_params = [config("ekf_rover_gazebo.yaml")]
    if on("use_imu"):
        filter_params.append(config("ekf_rover_gazebo_imu.yaml"))
    if on("use_gps"):
        filter_params.append(config("ekf_rover_gazebo_gps.yaml"))
    publish_tf = ParameterValue(LaunchConfiguration("publish_tf"), value_type=bool)
    filter_params += [*fast, sim_time, {"publish_tf": publish_tf}]

    return [
        Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            parameters=filter_params,
        ),
        own("covariance_relay", "covariance_relay"),
        own("steer_wheel_splitter", "steer_wheel_splitter"),
        own("wheel_body_velocity", "wheel_body_velocity", uses_clock=True),
        *(own("steer_wheel_relay", wheel, *wheel_files) for wheel in WHEELS),
    ]


def generate_launch_description():
    gps = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory(PKG), "launch", "gps_fusion.launch.py")
        ),
        launch_arguments={
            "gps_topic": LaunchConfiguration("gps_topic"),
            "use_sim_time": LaunchConfiguration("use_sim_time"),
        }.items(),
        condition=IfCondition(LaunchConfiguration("use_gps")),
    )
    return LaunchDescription(
        [
            *(
                DeclareLaunchArgument(name, default_value=default, description=text)
                for name, default, text in ARGUMENTS
            ),
            OpaqueFunction(function=nodes),
            gps,
        ]
    )
