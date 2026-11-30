"""Each node starts as a program and leaves cleanly, the controller with a last zero effort."""

import signal

import pytest
from rover_test_utils import NodeProcess, Probe, assert_clean_exit, settle, wait_for
from sensor_msgs.msg import JointState

pytestmark = pytest.mark.ros

SCRIPTS = ("swerve_kinematics", "wheel_controller", "wheel_odometry", "mock_adapter")


def command(script, *extra):
    from ament_index_python.packages import get_package_prefix

    return [f"{get_package_prefix('rover_mobility')}/lib/rover_mobility/{script}", *extra]


@pytest.mark.parametrize("script", SCRIPTS)
@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM])
def test_a_node_stops_cleanly_even_with_a_stopped_clock(ros, script, sig):
    probe = Probe("process_watcher")
    name = f"{script}_{int(sig)}"  # not a node an earlier test left in the discovery cache
    with ros.running(probe):
        extra = ("--ros-args", "-p", "use_sim_time:=true", "-r", f"__node:={name}")
        with NodeProcess(command(script, *extra)) as node:
            wait_for(lambda: name in probe.get_node_names(), 20, f"{script} to appear")
            settle(0.3)
            code = node.stop(sig)
    assert_clean_exit(code, node.output())


def test_the_controller_sends_zero_effort_on_the_way_out(ros):
    probe = Probe("effort_watcher")
    probe.listen("mobility/effort_cmd", JointState)
    with ros.running(probe), NodeProcess(command("wheel_controller")) as node:
        wait_for(lambda: probe.count("mobility/effort_cmd") > 3, 20, "efforts")
        before = probe.count("mobility/effort_cmd")
        code = node.stop(signal.SIGINT)
        settle(0.3)
        received = probe.messages("mobility/effort_cmd")
    assert_clean_exit(code, node.output())
    assert len(received) > before and list(received[-1].effort) == [0.0] * 8
