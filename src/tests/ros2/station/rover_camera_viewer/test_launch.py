"""viewer.launch.py opens its window on a virtual screen and stops cleanly."""

import pytest
from rover_test_utils import NodeProcess, Probe, assert_clean_exit, wait_for

pytestmark = pytest.mark.rostest


def test_the_launch_starts_the_viewer(ros):
    # offscreen: Qt draws the window without a screen, as in CI
    launch = NodeProcess(
        ["ros2", "launch", "rover_camera_viewer", "viewer.launch.py"],
        env={"QT_QPA_PLATFORM": "offscreen"},
    )
    probe = Probe("viewer_launch_probe")
    try:
        with ros.running(probe):
            wait_for(lambda: "camera_viewer" in probe.get_node_names(), 20, "the viewer")
    finally:
        assert_clean_exit(launch.stop(), launch.output())
