"""The mock stack with the real twist_mux: a command held through a stop stays held."""

import time

import pytest
from geometry_msgs.msg import TwistStamped
from rover_test_utils import NodeProcess, Probe, wait_for
from rover_test_utils.estop import EstopRelease
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool

pytestmark = pytest.mark.rostest

STILL = 1e-6  # rad/s of a wheel setpoint


class Operator:
    """Holds a speed on one source of the mux and reads the fastest wheel setpoint."""

    def __init__(self, probe, topic):
        self.probe = probe
        probe.listen("mobility/wheel_setpoints", JointState)
        self.source = probe.create_publisher(TwistStamped, topic, 10)

    def ask(self, stop):
        """Call the e-stop service and wait for its answer."""
        self.probe.call(SetBool, "safety/estop_request", SetBool.Request(data=stop))

    def hold(self, speed, seconds):
        """Send the speed for a while; the largest wheel speed asked for in that time."""
        before = self.probe.count("mobility/wheel_setpoints")
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            message = TwistStamped()
            message.twist.linear.x = speed
            self.source.publish(message)
            time.sleep(0.05)
        seen = self.probe.messages("mobility/wheel_setpoints")[before:]
        assert seen
        return max(abs(v) for m in seen for v in m.velocity[4:])


@pytest.mark.limit(120)
@pytest.mark.parametrize("source", ["cmd_vel_teleop", "cmd_vel_nav"])
def test_a_held_command_needs_a_zero_after_the_release(ros, source):
    stack = NodeProcess(["ros2", "launch", "rover_fakes", "mock.launch.py"])
    probe = Probe("release_probe")
    operator = Operator(probe, source)
    release = EstopRelease(probe)
    try:
        with ros.running(probe):
            wait_for(lambda: probe.count("mobility/wheel_setpoints") > 0, 40, "the stack")
            wait_for(lambda: probe.count_subscribers(source) > 0, 20, "the mux")
            release.wait(30)
            operator.hold(0.0, 0.5)
            assert operator.hold(0.5, 2.0) > 0.1
            operator.ask(True)
            operator.hold(0.5, 2.0)  # long enough for the mux to have passed nothing
            assert operator.hold(0.5, 0.5) <= STILL
            operator.ask(False)
            operator.hold(0.5, 0.5)  # the stop is on its way off
            assert operator.hold(0.5, 3.0) <= STILL
            operator.hold(0.0, 0.5)
            assert operator.hold(0.5, 2.0) > 0.1
    finally:
        stack.stop()


@pytest.mark.limit(120)
def test_a_teleop_that_goes_quiet_after_the_release_does_not_hold_the_goal_back(ros):
    """A priority 100 sender masks the first zero; the repeated zeros reach the drive after it."""
    stack = NodeProcess(["ros2", "launch", "rover_fakes", "mock.launch.py"])
    cancel = NodeProcess(
        ["ros2", "run", "rover_nav2", "goal_cancel", "--ros-args", "-r", "__node:=goal_cancel"]
    )
    probe = Probe("masked_probe")
    operator = Operator(probe, "cmd_vel_nav")
    teleop = probe.create_publisher(TwistStamped, "cmd_vel_teleop", 10)
    release = EstopRelease(probe)
    try:
        with ros.running(probe):
            wait_for(lambda: probe.count("mobility/wheel_setpoints") > 0, 40, "the stack")
            wait_for(lambda: probe.count_subscribers("cmd_vel_teleop") > 0, 20, "the mux")
            wait_for(
                lambda: "goal_cancel"
                in [i.node_name for i in probe.get_publishers_info_by_topic("cmd_vel_nav")],
                20,
                "goal_cancel",
            )
            release.wait(30)
            operator.hold(0.0, 0.5)
            assert operator.hold(0.5, 2.0) > 0.1
            operator.ask(True)
            operator.hold(0.5, 2.0)
            operator.ask(False)
            for _ in range(5):  # five zeros from the teleop right after the release, then quiet
                teleop.publish(TwistStamped())
                time.sleep(0.1)
            # once the mux has dropped the quiet teleop and goal_cancel has sent its zeros
            wait_for(lambda: operator.hold(0.5, 0.2) > 0.1, 2.5, "the held goal to move the rover")
    finally:
        cancel.stop()
        stack.stop()


@pytest.mark.limit(120)
def test_a_navigation_goal_moves_at_once_after_a_release(ros):
    """Nav2 sends no zero of its own: goal_cancel sends one, so no stall after the release."""
    stack = NodeProcess(["ros2", "launch", "rover_fakes", "mock.launch.py"])
    cancel = NodeProcess(
        [
            "ros2",
            "run",
            "rover_nav2",
            "goal_cancel",
            "--ros-args",
            "-r",
            "__node:=goal_cancel",
        ]
    )
    probe = Probe("goal_probe")
    operator = Operator(probe, "cmd_vel_nav")
    release = EstopRelease(probe)
    try:
        with ros.running(probe):
            wait_for(lambda: probe.count("mobility/wheel_setpoints") > 0, 40, "the stack")
            wait_for(lambda: probe.count_subscribers("cmd_vel_nav") > 0, 20, "the mux")
            wait_for(
                lambda: "goal_cancel"
                in [i.node_name for i in probe.get_publishers_info_by_topic("cmd_vel_nav")],
                20,
                "goal_cancel",
            )
            release.wait(30)
            operator.hold(0.0, 0.5)
            assert operator.hold(0.5, 2.0) > 0.1
            operator.ask(True)
            operator.hold(0.5, 2.0)
            assert operator.hold(0.5, 0.5) <= STILL
            operator.ask(False)
            # the release, then the zero of goal_cancel; no sender of ours: the goal's first command
            # moves the rover, with no zero from the test
            wait_for(lambda: operator.hold(0.5, 0.2) > 0.1, 2.5, "the goal to move the rover")
    finally:
        cancel.stop()
        stack.stop()
