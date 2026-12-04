"""The localisation algorithms: how to launch them side by side on one set of data and stop them.
No ROS here.

A comparison starts the wheel chain and the GPS conversion itself, and every filter without them. So
no filter depends on another one being selected, or working.
"""

import os
import signal
import subprocess
import time
from typing import NamedTuple

from ament_index_python.packages import get_package_share_directory


class Algorithm(NamedTuple):
    label: str
    package: str
    launch_file: str


ALGORITHMS = {
    "ekf": Algorithm("EKF (robot_localization)", "rover_ekf", "ekf.launch.py"),
    "ukf": Algorithm("UKF (robot_localization)", "rover_ukf", "ukf.launch.py"),
    "ukf_custom": Algorithm("UKF (own)", "rover_ukf_custom", "ukf_custom.launch.py"),
    "aekf": Algorithm("Adaptive EKF, Sage-Husa", "rover_aekf", "aekf.launch.py"),
    "aekf_paper": Algorithm("Adaptive EKF, paper", "rover_aekf_paper", "aekf_paper.launch.py"),
    "histogram": Algorithm(
        "Histogram filter", "rover_histogram_filter", "histogram_filter.launch.py"
    ),
}
# the constant odometry the GPS conversion takes the start of the rover from
START_TOPIC = "/compare/start"


def topic(name):
    """The estimate topic of one filter of a comparison."""
    return f"/compare/{name}"


def flag(value):
    return str(bool(value)).lower()


def launch_command(name, imu=False, gps=False, use_sim_time=False):
    """The ros2 launch command of one filter alone: no wheel chain, GPS conversion or transform."""
    algorithm = ALGORITHMS[name]
    return [
        "ros2", "launch", algorithm.package, algorithm.launch_file, f"odom_topic:={topic(name)}",
        f"use_imu:={flag(imu)}", f"use_gps:={flag(gps)}", f"use_sim_time:={flag(use_sim_time)}",
        "wheel_chain:=false", "publish_tf:=false", "gps_conversion:=false",
    ]  # fmt: skip


def chain_command(noisy=False, use_sim_time=False):
    """The wheel chain every filter reads. noisy puts the test noise on the wheels."""
    return [
        "ros2", "launch", "rover_localization_base", "wheel_odometry.launch.py",
        f"noisy_wheels:={flag(noisy)}", f"use_sim_time:={flag(use_sim_time)}",
    ]  # fmt: skip


def gps_command(use_sim_time=True):
    """The GPS conversion, with the navsat settings of rover_ekf."""
    config = os.path.join(get_package_share_directory("rover_ekf"), "config", "localization.yaml")
    return [
        "ros2", "launch", "rover_localization_base", "gps_fusion.launch.py",
        f"config_file:={config}", "gps_topic:=/gps/fix", f"odom_topic:={START_TOPIC}",
        f"use_sim_time:={flag(use_sim_time)}",
    ]  # fmt: skip


def start(command, log=subprocess.DEVNULL, env=None):
    """Start a command in a process group of its own, so that stop() reaches all it starts."""
    return subprocess.Popen(
        command,
        start_new_session=True,
        stdout=log,
        stderr=subprocess.STDOUT,
        env={**os.environ, **(env or {})},
    )


def stop(processes, patience=10.0):
    """Interrupt each process started by start() with its group, and make sure the group is gone."""
    for sig in (signal.SIGINT, signal.SIGTERM):
        alive = [p for p in processes if p.poll() is None]
        for p in alive:
            _signal_group(p, sig)
        deadline = time.monotonic() + patience
        while any(p.poll() is None for p in alive) and time.monotonic() < deadline:
            time.sleep(0.1)
    for p in processes:  # a Gazebo server can outlive its launch
        _signal_group(p, signal.SIGKILL)
        p.wait()


def _signal_group(process, sig):
    try:
        os.killpg(process.pid, sig)
    except ProcessLookupError:
        pass
