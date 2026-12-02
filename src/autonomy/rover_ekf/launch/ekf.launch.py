"""The robot_localization EKF and the GPS conversion, on top of the shared wheel chain.

The settings are config/localization.yaml, an argument given here wins over the file. The wheel
chain is started from rover_localization_base with its own settings, noisy_wheels is passed on.

ros2 launch rover_ekf ekf.launch.py use_imu:=true use_sim_time:=true    # against the simulator
"""

from rover_localization_base.rl_launch import robot_localization_launch


def generate_launch_description():
    return robot_localization_launch("rover_ekf", "ekf_node", "ekf_filter_node", "ekf")
