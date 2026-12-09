"""twist_mux with config/mux.yaml: the teleop beats navigation, and the stop blocks both."""

import time
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TwistStamped
from rcl_interfaces.srv import ListParameters
from rover_test_utils import (
    NodeProcess,
    Probe,
    settle,
    unknown_parameters,
    wait_for,
    yaml_parameters,
)
from std_msgs.msg import Bool

pytestmark = pytest.mark.rostest

MUX = Path(get_package_share_directory("rover_bringup")) / "config" / "mux.yaml"


class Declared:
    """The parameter names of the running mux, in the shape unknown_parameters reads."""

    def __init__(self, names):
        self._names = names

    def get_parameters_by_prefix(self, prefix):
        return dict.fromkeys(self._names)


class Sources:
    """A teleop, a navigation and a stop around the mux, and what comes out of it."""

    def __init__(self, probe):
        self.probe = probe
        probe.listen("cmd_vel", TwistStamped)
        self.teleop = probe.create_publisher(TwistStamped, "cmd_vel_teleop", 10)
        self.nav = probe.create_publisher(TwistStamped, "cmd_vel_nav", 10)
        self.stop = probe.create_publisher(Bool, "safety/estop", 10)

    def send(self, teleop=None, nav=None, seconds=1.0):
        """Send the given speeds for a while; the speeds the mux passed on in the second half."""
        end = time.monotonic() + seconds
        before = None
        while time.monotonic() < end:
            if before is None and time.monotonic() > end - seconds / 2:
                before = self.probe.count("cmd_vel")
            for publisher, speed in ((self.teleop, teleop), (self.nav, nav)):
                if speed is not None:
                    message = TwistStamped()
                    message.twist.linear.x = speed
                    publisher.publish(message)
            time.sleep(0.05)
        return {m.twist.linear.x for m in self.probe.messages("cmd_vel")[before:]}


def test_the_priorities_and_the_lock(ros):
    command = ["ros2", "run", "twist_mux", "twist_mux", "--ros-args", "--params-file", str(MUX)]
    mux = NodeProcess([*command, "-r", "cmd_vel_out:=cmd_vel"])
    probe = Probe("mux_probe")
    sources = Sources(probe)
    try:
        with ros.running(probe):
            for topic in ("cmd_vel_teleop", "cmd_vel_nav", "safety/estop"):
                wait_for(lambda t=topic: probe.count_subscribers(t) > 0, 20, topic)
            client = probe.create_client(ListParameters, "/twist_mux/list_parameters")
            wait_for(client.service_is_ready, 20, "the parameters of the mux")
            future = client.call_async(ListParameters.Request())
            wait_for(future.done, 10, "the parameter list")
            params = yaml_parameters(MUX, "twist_mux")
            assert unknown_parameters(Declared(future.result().result.names), params) == []
            assert sources.send(nav=0.2) == {0.2}
            assert sources.send(teleop=0.5, nav=0.2) == {0.5}
            sources.stop.publish(Bool(data=True))
            settle(0.3)
            assert sources.send(teleop=0.5, nav=0.2) == set()
            sources.stop.publish(Bool(data=False))
            settle(0.8)  # the teleop's last message ages out
            assert sources.send(nav=0.2) == {0.2}
    finally:
        mux.stop()
