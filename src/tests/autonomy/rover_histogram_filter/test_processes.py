"""The installed program: bad parameters are refused by name, and an interrupt exits cleanly."""

import signal
import sys
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix
from rover_test_utils import NodeProcess, Probe, assert_clean_exit, wait_for

pytestmark = pytest.mark.ros


def command(*parameters):
    # the program itself, without ros2 run in between, so the exit code is the node's
    program = (
        Path(get_package_prefix("rover_histogram_filter"))
        / "lib"
        / "rover_histogram_filter"
        / "histogram_filter"
    )
    argv = [sys.executable, str(program), "--ros-args"]
    for parameter in parameters:
        argv += ["-p", parameter]
    return argv


@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM])
def test_an_interrupted_node_exits_without_a_traceback(ros, sig):
    probe = Probe("watcher")
    with ros.running(probe), NodeProcess(command()) as node:
        wait_for(
            lambda: "histogram_filter_node" in probe.get_node_names(), 30, "histogram_filter_node"
        )
        assert_clean_exit(node.stop(sig), node.output())


@pytest.mark.parametrize(
    "parameter,name",
    [
        ("filter.rate:=0.0", "filter.rate"),
        ("filter.rate:=-5.0", "filter.rate"),
        ("grid.resolution:=0.0", "grid.resolution"),
        ("grid.half_size:=0.1", "window"),
        ("grid.yaw_bins:=2", "yaw bins"),
        ("velocity.max_dt:=.nan", "velocity.max_dt"),
    ],
)
def test_a_bad_parameter_stops_the_node_and_is_named(parameter, name):
    with NodeProcess(command(parameter)) as node:
        assert node.wait_exit(60) not in (None, 0)
        assert name in node.output()
