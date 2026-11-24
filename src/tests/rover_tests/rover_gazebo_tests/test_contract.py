"""The running nodes must publish and subscribe exactly what contract.yaml says."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_gazebo.control_node import ExplicitPidControlNode
from rover_gazebo.qos import MODE_QOS
from rover_gazebo.rocker_coupling_node import RockerCouplingNode
from rover_gazebo.rocker_hold_node import RockerHoldNode
from rover_gazebo.rover_kinematics_node import RoverKinematicsNode
from rover_test_utils import Probe, contract_problems, load_contract
from std_msgs.msg import String

CONTRACT = load_contract(Path(get_package_share_directory("rover_gazebo")) / "contract.yaml")
# Gazebo bridges topics in, the nodes do not publish them
SIM_ONLY = {"bridged_from_gazebo"}

pytestmark = pytest.mark.ros


@pytest.fixture
def watcher(ros):
    p = Probe("contract_watcher")
    with ros.running(p):
        yield p


def test_the_contract_has_no_unknown_sections():
    assert set(CONTRACT) <= {"package", "status", "subscribes", "publishes"} | SIM_ONLY


@pytest.mark.parametrize("coupling", [RockerCouplingNode, RockerHoldNode])
def test_the_nodes_match_the_contract(ros, watcher, coupling):
    # the coupling node and the hold node publish the same rocker topic, one of them runs
    nodes = [RoverKinematicsNode(), ExplicitPidControlNode(), coupling()]
    names = [n.get_name() for n in nodes]
    with ros.running(*nodes):
        # the joint state and odometry subscriptions exist only in explicit_pid mode
        mode = watcher.create_publisher(String, "rover/steer_mode", MODE_QOS)
        mode.publish(String(data="explicit_pid"))
        problems = contract_problems(watcher, CONTRACT, names, timeout=10)
    assert problems == []
