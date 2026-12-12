"""cameras.launch.py with no camera and no board: every node runs and the feed still flows."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rclpy.qos import qos_profile_sensor_data
from rover_test_utils import NodeProcess, Probe, assert_clean_exit, wait_for
from sensor_msgs.msg import CompressedImage

pytestmark = pytest.mark.rostest


def test_the_launch_runs_with_every_camera_offline(ros, tmp_path):
    local = tmp_path / "cameras_local.yaml"  # two cameras, at addresses that refuse at once
    local.write_text(
        "/**:\n  ros__parameters:\n    camera_names: [cam1, cam2]\n"
        "    cameras:\n      cam1: {address: 127.0.0.1}\n      cam2: {address: 127.0.0.1}\n"
    )
    launch = NodeProcess(
        ["ros2", "launch", "rover_cameras", "cameras.launch.py", f"params:={local}"]
    )
    probe = Probe("cameras_launch_probe")
    probe.listen("cameras/tiled/compressed", CompressedImage, qos_profile_sensor_data)
    try:
        with ros.running(probe):
            probe.wait_for_messages("cameras/tiled/compressed", 5, timeout=30)
            wanted = {"camera_driver_cam1", "camera_driver_cam2", "camera_tiler", "camera_servo"}
            wait_for(lambda: wanted <= set(probe.get_node_names()), 20, "all nodes")
            assert "camera_driver_cam3" not in probe.get_node_names()
    finally:
        assert_clean_exit(launch.stop(), launch.output())
    assert Path(get_package_share_directory("rover_cameras"), "config", "cameras.yaml").is_file()
