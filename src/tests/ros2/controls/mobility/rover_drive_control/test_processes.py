"""Each node starts as a program and leaves cleanly, the controller with a last zero effort."""

import signal

import pytest
import yaml
from rover_drive_control.settings import PackageFiles
from rover_test_utils import NodeProcess, Probe, assert_clean_exit, settle, wait_for
from sensor_msgs.msg import JointState

pytestmark = pytest.mark.ros

SCRIPTS = ("swerve_kinematics", "wheel_controller", "wheel_odometry", "model_joints")


def command(script, *extra):
    from ament_index_python.packages import get_package_prefix

    program = f"{get_package_prefix('rover_drive_control')}/lib/rover_drive_control/{script}"
    return [program, *PackageFiles().cli_args(script), *extra]


def any_name(script, folder):
    """The node's values under "/**", so that they reach it under another node name."""
    values = {}
    for path in PackageFiles().parameters(script):
        with open(path) as f:
            for block in yaml.safe_load(f).values():
                values.update(block["ros__parameters"])
    path = folder / "any_name.yaml"
    path.write_text(yaml.safe_dump({"/**": {"ros__parameters": values}}))
    return str(path)


@pytest.mark.parametrize("script", SCRIPTS)
@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM])
def test_a_node_stops_cleanly_even_with_a_stopped_clock(ros, tmp_path, script, sig):
    probe = Probe("process_watcher")
    name = f"{script}_{int(sig)}"  # not a node an earlier test left in the discovery cache
    with ros.running(probe):
        extra = ("--params-file", any_name(script, tmp_path), "-p", "use_sim_time:=true")
        extra += ("-r", f"__node:={name}")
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
