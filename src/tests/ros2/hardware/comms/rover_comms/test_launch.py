"""comms.launch.py starts the nodes site.yaml lists for each gateway, and they stop cleanly."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_test_utils import NodeProcess, Probe, assert_clean_exit, wait_for

pytestmark = pytest.mark.rostest

SHARE = Path(get_package_share_directory("rover_comms"))


@pytest.mark.parametrize(
    "host,nodes",
    [
        ("base1", {"link_echo", "link_heartbeat"}),
        ("rpi", {"link_watchdog", "bridge_supervisor", "link_probe"}),
    ],
)
def test_comms_launch_starts_the_nodes_of_the_host(ros, host, nodes):
    # the package's own site file, not ROVER_SITE: after an install that names other computers
    site = SHARE / "config" / "site.yaml"
    launch = NodeProcess(
        ["ros2", "launch", "rover_comms", "comms.launch.py", f"host:={host}", f"site:={site}"]
    )
    probe = Probe("comms_launch_probe")
    try:
        with ros.running(probe):
            wait_for(lambda: nodes <= set(probe.get_node_names()), 20, f"{nodes}")
    finally:
        assert_clean_exit(launch.stop(), launch.output())
