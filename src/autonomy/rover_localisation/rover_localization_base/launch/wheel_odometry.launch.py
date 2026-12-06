"""The wheel chain every localization filter runs: joint states to wheel and body velocities.

Needs a running robot or simulator. The settings are config/localization_base.yaml, an argument
given here wins.

ros2 launch rover_localization_base wheel_odometry.launch.py noisy_wheels:=true
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rover_localization_base.rl_settings import WHEELS
from rover_localization_base.wheel_settings import (
    SWITCHES,
    load_wheel_settings,
    node_parameters,
    wheel_switches,
)

PKG = "rover_localization_base"
ARGUMENTS = (
    ("base_config_file", "", "settings file, config/localization_base.yaml when empty"),
    ("noisy_wheels", "", "inject the filter test noise into the wheel readings"),
    ("high_rate", "", "use every wheel sample, for feedback faster than 100 Hz"),
    ("use_sim_time", "", "take time from /clock, true in a simulator"),
)  # an empty value means the value in the settings file


def nodes(context):
    settings = load_wheel_settings(LaunchConfiguration("base_config_file").perform(context))
    on = wheel_switches(settings, {n: LaunchConfiguration(n).perform(context) for n in SWITCHES})
    parameters = node_parameters(settings, on)

    def own(executable, name):
        return Node(
            package=PKG,
            executable=executable,
            name=name,
            output="screen",
            parameters=[parameters[name]],
        )

    return [
        own("covariance_relay", "covariance_relay"),
        own("steer_wheel_splitter", "steer_wheel_splitter"),
        own("wheel_body_velocity", "wheel_body_velocity"),
        *(own("steer_wheel_relay", wheel) for wheel in WHEELS),
    ]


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
