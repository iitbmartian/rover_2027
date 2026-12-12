"""The rover in headless Gazebo: it spawns, its controllers start, and it drives.

Run with: rover test sim
"""

import os
import re
import signal
import subprocess
from pathlib import Path

import pytest
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader
from rover_test_utils import NodeProcess, Probe, wait_for
from rover_test_utils.estop import EstopRelease
from rover_test_utils.waiting import settle
from sensor_msgs.msg import JointState

pytestmark = pytest.mark.sim

ACTIVE = {"steer_pid_controller", "wheel_pid_controller", "rocker_coupling_controller"}
WHEEL_RADIUS = 0.14985  # m


def start_sim(world):
    # a Gazebo partition of its own, so another simulator on the machine is not touched
    env = {"GZ_PARTITION": f"rover_test_{os.getpid()}"}
    command = ["ros2", "launch", "rover_bringup", "sim.launch.py", f"world:={world}"]
    command += ["gui:=false", "teleop_gui:=false"]
    return NodeProcess(command, env=env)


@pytest.fixture
def probe(ros):
    node = Probe("sim_probe", parameter_overrides=[Parameter("use_sim_time", value=True)])
    with ros.running(node):
        yield node


def wait_until_ready(probe, sim):
    client = probe.create_client(ListControllers, "/controller_manager/list_controllers")

    def ready():
        assert sim.alive(), sim.output()[-3000:]
        if not client.service_is_ready():
            return False
        future = client.call_async(ListControllers.Request())
        wait_for(future.done, 10, "the controller list")
        return {c.name for c in future.result().controller if c.state == "active"} >= ACTIVE

    try:
        wait_for(ready, 120, f"active controllers {sorted(ACTIVE)}", interval=1.0)
    except AssertionError as err:
        raise AssertionError(f"{err}\nsimulator output:\n{sim.output()[-4000:]}") from None


def sim_seconds(probe):
    return probe.get_clock().now().nanoseconds * 1e-9


@pytest.mark.limit(240)
def test_the_rover_spawns_and_drives_forward(probe):
    # best effort: a slow reliable subscriber can hold back the publisher inside the simulator
    probe.listen("odom", Odometry, qos_profile_sensor_data)
    probe.listen("gz/joint_states", JointState, qos_profile_sensor_data)
    pub = probe.create_publisher(TwistStamped, "cmd_vel", 10)

    def drive():
        msg = TwistStamped()
        msg.header.stamp = probe.get_clock().now().to_msg()
        msg.twist.linear.x = 0.5
        pub.publish(msg)

    release = EstopRelease(probe)
    sim = start_sim("flat.sdf")
    try:
        wait_until_ready(probe, sim)
        release.wait(30)
        start = probe.wait_for_messages("odom", timeout=30)[-1].pose.pose.position.x
        probe.create_timer(0.05, drive)
        begin = sim_seconds(probe)
        wait_for(lambda: sim_seconds(probe) - begin > 6.0, 120, "6 s of simulated driving")
        moved = probe.messages("odom")[-1].pose.pose.position.x - start
        joints = probe.messages("gz/joint_states")[-1]
        velocity = dict(zip(joints.name, joints.velocity, strict=True))
    finally:
        sim.stop(signal.SIGINT, timeout=30)
    assert moved > 1.5, f"moved {moved:.2f} m"
    for station in GeometryLoader.load(GeometryLoader.default_path()).stations:
        joint = station.drive_joint
        assert abs(velocity[joint]) == pytest.approx(0.5 / WHEEL_RADIUS, rel=0.1), joint


def processes_of(sim, program):
    """The ids of the simulator's processes that run this program."""
    found = []
    for folder in Path("/proc").glob("[0-9]*"):
        try:
            argv = (folder / "cmdline").read_bytes().decode().split("\0")
            group = os.getpgid(int(folder.name))
        except (OSError, UnicodeDecodeError):
            continue  # gone meanwhile
        if group == sim.proc.pid and any(Path(a).name.startswith(program) for a in argv[:2]):
            found.append(int(folder.name))
    return found


# the adapter commands the torques, and without the bridge it gets no clock to do it by
@pytest.mark.limit(240)
@pytest.mark.parametrize("victim", ["gazebo_adapter", "parameter_bridge"])
def test_the_wheels_stop_when_what_commands_them_is_killed(probe, victim):
    # published by the controller manager inside the simulator, so neither victim carries it
    probe.listen("gz/joint_states", JointState, qos_profile_sensor_data)
    pub = probe.create_publisher(TwistStamped, "cmd_vel", 10)

    def drive():
        msg = TwistStamped()
        msg.header.stamp = probe.get_clock().now().to_msg()
        msg.twist.linear.x = 0.4
        pub.publish(msg)

    joints = [
        station.drive_joint
        for station in GeometryLoader.load(GeometryLoader.default_path()).stations
    ]

    def fastest():
        latest = probe.messages("gz/joint_states")[-1]
        velocity = dict(zip(latest.name, latest.velocity, strict=True))
        return max(abs(velocity[joint]) for joint in joints)

    release = EstopRelease(probe)
    sim = start_sim("flat.sdf")
    try:
        wait_until_ready(probe, sim)
        release.wait(30)
        probe.wait_for_messages("gz/joint_states", timeout=30)
        # a wall clock, as of an operator who goes on sending when the simulated clock is gone
        probe.create_timer(0.05, drive, clock=Clock(clock_type=ClockType.STEADY_TIME))
        wait_for(lambda: fastest() > 2.0, 60, "the wheels to turn", interval=0.1)
        # kill in steady driving: the torque of the start is not the one that keeps a wheel turning
        settle(5.0)
        assert fastest() > 2.0
        pids = processes_of(sim, victim)
        assert len(pids) == 1, pids
        os.kill(pids[0], signal.SIGKILL)
        wait_for(lambda: fastest() < 0.2, 20, "the wheels to stop", interval=0.1)
        settle(2.0)
        assert fastest() < 0.2
    finally:
        sim.stop(signal.SIGINT, timeout=30)


# the most failed checks the old implementation had in each world, the port must be no worse.
# Flat ground varies between runs: 4 to 8 were seen.
PASS_MARK = {("flat.sdf", "flat"): 8, ("ledge.sdf", "obstacle"): 0, ("bars.sdf", "obstacle"): 3}


@pytest.mark.limit(900)
@pytest.mark.parametrize("world,suite", PASS_MARK)
def test_the_stability_suite_is_no_worse_than_the_old_implementation(probe, world, suite):
    sim = start_sim(world)
    try:
        wait_until_ready(probe, sim)
        result = subprocess.run(
            ["ros2", "run", "rover_tests", "stability_test.py", "--suite", suite],
            capture_output=True,
            text=True,
            timeout=780,
        )
    finally:
        sim.stop(signal.SIGINT, timeout=30)
    summary = re.findall(r"^(\d+) failed check", result.stdout, re.M)
    assert summary, result.stdout[-3000:] + result.stderr[-2000:]
    assert int(summary[-1]) <= PASS_MARK[(world, suite)], result.stdout[-4000:]
