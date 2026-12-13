"""The simulators a test can run in: how to start one, and what it has to give. No ROS here.

Both give the same topics, so that one run serves them: /odom (the truth), /imu/data, /gps/fix, and
the drive stack's mobility/joint_states. Gazebo starts with its launch file, has a /clock and is
started and stopped by the run. Unity is started by a person: the run starts the drive stack and the
endpoint Unity connects to, and waits for Unity to connect (press Play). Unity has no /clock, so
every node runs on the real clock.
"""

import os
from typing import NamedTuple

from localisation_testing.filters import base_argument
from localisation_testing.scenarios import UNITY_WORLDS, WORLDS

SIM_COMMAND = ["ros2", "launch", "rover_bringup", "sim.launch.py"]
ODOMETRY_COMMAND = ["ros2", "launch", "rover_drive_control", "mobility_nodes.launch.py"]
UNITY_COMMAND = ["ros2", "launch", "rover_bringup", "mobility.launch.py"]
UNITY_IP = "127.0.0.1"
UNITY_WAIT = 900.0  # s a run waits for Unity to connect and publish


class Simulator(NamedTuple):
    label: str
    worlds: tuple
    sim_time: bool  # has a /clock that every node follows
    window: bool  # the run can open or hide the simulator's window
    startup: float  # s to start the simulator and what a run starts, for the estimate of the time


SIMULATORS = {
    "gazebo": Simulator("Gazebo", WORLDS, True, True, 50.0),
    "unity": Simulator("Unity", UNITY_WORLDS, False, False, 30.0),
}


def gazebo_command(world, gui=False, base=""):
    window = str(bool(gui)).lower()
    command = [*SIM_COMMAND, f"world:={world}.sdf", f"gui:={window}", "teleop_gui:=false"]
    return command + base_argument(base)


def odometry_command():
    """The drive stack's wheel odometry, which the Gazebo target of rover_bringup does not start.

    It gives mobility/wheel_odom, the body velocity that both wheel inputs of the filters use.
    Unity's target starts it already.
    """
    return [*ODOMETRY_COMMAND, "nodes:=wheel_odometry", "use_sim_time:=true"]


def unity_command(ip=""):
    """The drive stack for Unity and the endpoint it connects to, nothing that moves the rover."""
    ip = ip or os.environ.get("UNITY_ROS_IP", UNITY_IP)
    return [
        *UNITY_COMMAND, "domain:=unity", "input:=none", "unity_control:=setpoint",
        "use_sim_time:=false", f"ros_ip:={ip}",
    ]  # fmt: skip


def simulator_command(simulator, world, gui=False, base=""):
    if simulator == "unity":
        return unity_command()
    return gazebo_command(world, gui, base)
