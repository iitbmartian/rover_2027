"""The wheel relays of the filters: mobility/joint_states to one body velocity per wheel, and the
IMU covariance relay. The body velocity of the whole rover comes from the drive stack
(mobility/wheel_odom), not from here. With wheel_input:=wheel_odometry only the IMU relay starts:
the filters read that topic instead of the wheels, with noisy_wheels a noisy copy of it.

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
    (
        "wheel_input",
        "",
        "individual_wheels, wheel_odometry (mobility/wheel_odom instead of the wheels) or both",
    ),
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

    actions = [own("covariance_relay", "covariance_relay")]
    if "noisy_wheel_odometry" in parameters:  # wheel_odometry with noisy_wheels
        actions.append(
            Node(
                package=PKG,
                executable="noisy_wheel_odometry.py",
                name="noisy_wheel_odometry",
                output="screen",
                parameters=[parameters["noisy_wheel_odometry"]],
            )
        )
    if "steer_wheel_splitter" in parameters:  # not with wheel_odometry, the drive stack has done it
        actions.append(own("steer_wheel_splitter", "steer_wheel_splitter"))
        actions += [own("steer_wheel_relay", wheel) for wheel in WHEELS]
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
