"""The five filters: how to launch them side by side, and how to stop what was started. No ROS."""

import os
import signal
import subprocess
import time

FILTERS = {  # name: (package, launch file)
    "ekf": ("rover_ekf", "ekf.launch.py"),
    "ukf": ("rover_ukf", "ukf.launch.py"),
    "aekf": ("rover_aekf", "aekf.launch.py"),
    "aekf_paper": ("rover_aekf_paper", "aekf_paper.launch.py"),
    "histogram": ("rover_histogram_filter", "histogram_filter.launch.py"),
}
CHAIN_OWNER = "ekf"  # runs the wheel chain, the GPS conversion and publishes odom -> base_footprint


def topic(name):
    """The estimate topic of one filter of a comparison."""
    return f"/compare/{name}"


def flag(value):
    return str(bool(value)).lower()


def launch_command(name, imu=False, gps=False, noisy=False, use_sim_time=False):
    """The ros2 launch command of one filter among all of them.

    What there may only be one of is started by CHAIN_OWNER: the wheel chain, and with it the wheel
    noise, so that every filter gets the same noisy readings, the GPS conversion and the transform.
    """
    package, launch_file = FILTERS[name]
    command = ["ros2", "launch", package, launch_file, f"odom_topic:={topic(name)}"]
    command += [f"use_imu:={flag(imu)}", f"use_gps:={flag(gps)}"]
    command += [f"use_sim_time:={flag(use_sim_time)}"]
    if name == CHAIN_OWNER:
        return [*command, f"noisy_wheels:={flag(noisy)}"]
    return [*command, "wheel_chain:=false", "publish_tf:=false", "gps_conversion:=false"]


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
