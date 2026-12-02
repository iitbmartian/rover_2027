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
        Path(get_package_prefix("rover_aekf_paper")) / "lib" / "rover_aekf_paper" / "aekf_paper"
    )
    argv = [sys.executable, str(program), "--ros-args"]
    for parameter in parameters:
        argv += ["-p", parameter]
    return argv


@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM])
def test_an_interrupted_node_exits_without_a_traceback(ros, sig):
    probe = Probe("watcher")
    with ros.running(probe), NodeProcess(command()) as node:
        wait_for(lambda: "aekf_paper_node" in probe.get_node_names(), 30, "aekf_paper_node")
        assert_clean_exit(node.stop(sig), node.output())


@pytest.mark.parametrize(
    "parameter,name",
    [
        ("filter.rate:=0.0", "filter.rate"),
        ("filter.rate:=-5.0", "filter.rate"),
        ("filter.max_covariance_trace:=.nan", "filter.max_covariance_trace"),
        ("adaptation.alpha:=1.5", "alpha"),
        ("filter.process_noise_diagonal:=[0.1,0.1]", "process noise"),
        ("sources.wheels.fuse:=vx,speed", "unknown states"),
    ],
)
def test_a_bad_parameter_stops_the_node_and_is_named(parameter, name):
    with NodeProcess(command(parameter)) as node:
        assert node.wait_exit(60) not in (None, 0)
        assert name in node.output()
