"""bio_control.launch.py starts the five nodes; with no box selected, active_box is 0."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_node_kit.node.qos import LATCHED
from rover_test_utils import NodeProcess, Probe, contract_problems, load_contract, wait_for
from std_msgs.msg import UInt8

pytestmark = pytest.mark.rostest

SHARE = Path(get_package_share_directory("rover_bio_control"))
NODES = [
    "box_supervisor",
    "assay_supervisor",
    "assay_model",
    "panorama_supervisor",
    "panorama_stitcher",
]


def test_the_launch_starts_every_node_as_the_contract_says(ros):
    launch = NodeProcess(["ros2", "launch", "rover_bio_control", "bio_control.launch.py"])
    probe = Probe("bio_control_launch_probe")
    probe.listen("biobox/active_box", UInt8, LATCHED)
    try:
        with ros.running(probe):
            wait_for(lambda: probe.messages("biobox/active_box"), 30, "biobox/active_box")
            assert probe.messages("biobox/active_box")[-1].data == 0
            contract = load_contract(SHARE / "contract.yaml")
            assert contract_problems(probe, contract, NODES, timeout=30) == []
    finally:
        launch.stop()
