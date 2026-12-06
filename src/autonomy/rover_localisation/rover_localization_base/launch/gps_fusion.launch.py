"""navsat_transform_node: turn a NavSatFix into odometry/gps, which the filter can fuse.

    gps_topic (NavSatFix) -> gps_relay  \\
    imu_topic (Imu)                      > navsat_transform_node -> odometry/gps
    odometry/filtered                   /

Included by the launch file of a filter with use_gps:=true. The settings are the `gps` and `navsat`
sections of config/localization_base.yaml. The first fixes are averaged for the origin, so the rover
has to stand still for the first seconds. The simulator has a GPS on /gps/fix. Not tried with a real
receiver.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rover_localization_base.base_settings import load_base
from rover_localization_base.rl_settings import (
    FILTER_SWITCHES,
    gps_topic,
    navsat_parameters,
    switches,
)
from rover_localization_base.wheel_settings import gps_relay_parameters


def navsat(context):
    def argument(name):
        return LaunchConfiguration(name).perform(context)

    base = load_base(argument("base_config_file"))
    on = switches(base, FILTER_SWITCHES, {"use_sim_time": argument("use_sim_time")})
    imu_topic = argument("imu_topic") or base["sensors"]["imu"]["topic"]
    settings = {"navsat": base["navsat"] | {"imu_topic": imu_topic}}
    params, imu_topic = navsat_parameters(settings, on)
    topic = gps_topic(base, argument("gps_topic"))
    odom_topic = argument("odom_topic") or "odometry/filtered"
    return [
        Node(
            package="rover_localization_base",
            executable="gps_relay",
            name="gps_relay",
            output="screen",
            parameters=[gps_relay_parameters(base)],
            remappings=[("gps/fix", topic)],
        ),
        Node(
            package="robot_localization",
            executable="navsat_transform_node",
            name="navsat_transform_node",
            output="screen",
            parameters=[params],
            remappings=[
                ("imu", imu_topic),
                ("gps/fix", "gps_relay"),
                ("odometry/filtered", odom_topic),
            ],
        ),
    ]


def generate_launch_description():
    empty = "an empty value means the value in the settings file"
    return LaunchDescription(
        [
            DeclareLaunchArgument("base_config_file", default_value="", description=empty),
            DeclareLaunchArgument("gps_topic", default_value="", description=empty),
            DeclareLaunchArgument("imu_topic", default_value="", description=empty),
            DeclareLaunchArgument("use_sim_time", default_value="", description=empty),
            DeclareLaunchArgument("odom_topic", default_value="", description="estimate topic"),
            OpaqueFunction(function=navsat),
        ]
    )
