"""The robot_localization UKF and the GPS conversion, on top of the shared wheel chain.

The settings are config/localization.yaml, an argument given here wins over the file. The wheel
chain is started from rover_localization_base with its own settings, noisy_wheels is passed on.

ros2 launch rover_ukf ukf.launch.py use_imu:=true use_sim_time:=true    # against the simulator
"""

from rover_localization_base.rl_launch import filter_launch_description


def generate_launch_description():
    return filter_launch_description("rover_ukf", "ukf_node", "ukf_filter_node", "ukf")
