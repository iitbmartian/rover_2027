"""The mock stack with the real twist_mux: a command held through a stop stays held."""

import time

import pytest
from geometry_msgs.msg import TwistStamped
from rover_test_utils import NodeProcess, Probe, wait_for
from rover_test_utils.estop import EstopRelease
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

pytestmark = pytest.mark.rostest

STILL = 1e-6  # rad/s of a wheel setpoint


class Operator:
    """Holds a speed on one source of the mux and reads the fastest wheel setpoint."""

    def __init__(self, probe, topic):
        self.probe = probe
        probe.listen("mobility/wheel_setpoints", JointState)
        self.source = probe.create_publisher(TwistStamped, topic, 10)
        self.request = probe.create_publisher(Bool, "safety/estop_request", 10)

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
            operator.request.publish(Bool(data=True))
            operator.hold(0.5, 2.0)  # long enough for the mux to have passed nothing
            assert operator.hold(0.5, 0.5) <= STILL
            operator.request.publish(Bool(data=False))
            operator.hold(0.5, 0.5)  # the stop is on its way off
            assert operator.hold(0.5, 3.0) <= STILL
            operator.hold(0.0, 0.5)
            assert operator.hold(0.5, 2.0) > 0.1
    finally:
        stack.stop()
