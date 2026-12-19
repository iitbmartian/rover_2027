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

import psutil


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
WHEEL_INPUT_TEXT = {"individual_wheels": "individual wheels", "wheel_odometry": "wheel odometry"}
SEPARATOR = "_"  # in the key of a filter that runs once for each of several wheel inputs
# (one: ROS refuses a double underscore in a topic or a node name)
# the constant odometry the GPS conversion takes the start of the rover from
START_TOPIC = "/compare/start"


def topic(name):
    """The estimate topic of one filter of a comparison."""
    return f"/compare/{name}"


class Instance(NamedTuple):
    """One filter of a run: with several wheel inputs every algorithm runs once for each of them."""

    key: str  # names its estimate topic, its node and its entries in the result
    algorithm: str
    wheel_input: str

    @property
    def suffix(self):
        """What is added to the name of its node, so that the copies do not clash."""
        return self.key[len(self.algorithm) :]


def instances(algorithms, wheel_inputs):
    """The filters of a run. The key is the algorithm alone when there is one wheel input."""
    many = len(wheel_inputs) > 1
    return [
        Instance(f"{a}{SEPARATOR}{m}" if many else a, a, m)
        for a in algorithms
        for m in wheel_inputs
    ]


def label_of(key):
    """The name of a filter for people: the algorithm, and the wheel input when it has one."""
    algorithm, mode = key, ""
    for known in WHEEL_INPUT_TEXT:
        if key.endswith(SEPARATOR + known):
            algorithm, mode = key[: -len(known) - len(SEPARATOR)], known
    text = ALGORITHMS[algorithm].label if algorithm in ALGORITHMS else algorithm
    return f"{text}, {WHEEL_INPUT_TEXT.get(mode, mode)}" if mode else text


def chain_input(wheel_inputs):
    """What the wheel chain has to serve: the one input, or both."""
    return "both" if len(set(wheel_inputs)) > 1 else next(iter(wheel_inputs))


def flag(value):
    return str(bool(value)).lower()


def base_argument(base):
    """The launch argument for the base settings of a run, none for those of the package."""
    return [f"base_config_file:={base}"] if base else []


def launch_command(
    name, imu=False, gps=False, use_sim_time=False, base="", wheel_input="individual_wheels",
    noisy=False, key="",
):  # fmt: skip
    """The ros2 launch command of one filter alone: no wheel chain, GPS conversion or transform.

    noisy tells the filter that the wheels carry the test noise, which with wheel_input
    "wheel_odometry" decides what topic it reads. key is that of its Instance, empty for the
    algorithm alone: it names the estimate topic and the node.
    """
    algorithm = ALGORITHMS[name]
    key = key or name
    suffix = [f"name_suffix:={key[len(name) :]}"] if key != name else []
    return [
        "ros2", "launch", algorithm.package, algorithm.launch_file, f"odom_topic:={topic(key)}",
        f"use_imu:={flag(imu)}", f"use_gps:={flag(gps)}", f"use_sim_time:={flag(use_sim_time)}",
        "wheel_chain:=false", "publish_tf:=false", "gps_conversion:=false",
        f"wheel_input:={wheel_input}", f"noisy_wheels:={flag(noisy)}", *suffix,
        *base_argument(base),
    ]  # fmt: skip


def chain_command(noisy=False, use_sim_time=False, base="", wheel_input="individual_wheels"):
    """The wheel chain every filter reads. noisy puts the test noise on the wheels.

    With wheel_input "wheel_odometry" it starts the IMU relay only, and with noise the node that
    adds it to the body velocity. "both" starts what each of them needs, for filters of both.
    """
    return [
        "ros2", "launch", "rover_localization_base", "wheel_odometry.launch.py",
        f"noisy_wheels:={flag(noisy)}", f"use_sim_time:={flag(use_sim_time)}",
        f"wheel_input:={wheel_input}", *base_argument(base),
    ]  # fmt: skip


def gps_command(use_sim_time=True, base=""):
    """The GPS conversion, which takes the start of the rover from START_TOPIC."""
    return [
        "ros2", "launch", "rover_localization_base", "gps_fusion.launch.py",
        "gps_topic:=/gps/fix", f"odom_topic:={START_TOPIC}",
        f"use_sim_time:={flag(use_sim_time)}", *base_argument(base),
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
    """Interrupt each process started by start() with its group, and make sure all it started is
    gone."""
    for sig in (signal.SIGINT, signal.SIGTERM):
        alive = [p for p in processes if p.poll() is None]
        for p in alive:
            _signal(os.killpg, p.pid, sig)
        deadline = time.monotonic() + patience
        while any(p.poll() is None for p in alive) and time.monotonic() < deadline:
            time.sleep(0.1)
    # a Gazebo server can outlive its launch, in a process group of its own: what is left of a
    # command is found by the session that start() gave it
    for p in processes:
        _signal(os.killpg, p.pid, signal.SIGKILL)
        for pid in session_members(p.pid):
            _signal(os.kill, pid, signal.SIGKILL)
        p.wait()


def session_members(session):
    """The process ids of everything running in a session."""
    found = []
    for pid in psutil.pids():
        try:
            if os.getsid(pid) == session:
                found.append(pid)
        except (ProcessLookupError, PermissionError):
            pass
    return found


def _signal(send, target, sig):
    try:
        send(target, sig)
    except ProcessLookupError:
        pass
