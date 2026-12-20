"""cameras.launch.py with no camera and no board: every node runs and the feed still flows."""

import subprocess

import pytest
from rcl_interfaces.srv import GetParameters
from rclpy.qos import qos_profile_sensor_data
from rover_configs import ConfigFiles
from rover_test_utils import NodeProcess, Probe, assert_clean_exit, wait_for
from sensor_msgs.msg import CompressedImage

pytestmark = pytest.mark.rostest


NO_SCREEN = {"DISPLAY": "", "WAYLAND_DISPLAY": ""}


def launch_two_cameras(tmp_path, *arguments, env=None):
    local = tmp_path / "cameras_local.yaml"  # two cameras, at addresses that refuse at once
    local.write_text(
        "/**:\n  ros__parameters:\n    camera_names: [cam1, cam2]\n"
        "    cameras:\n      cam1: {address: 127.0.0.1}\n      cam2: {address: 127.0.0.1}\n"
    )
    command = ["ros2", "launch", "rover_cameras", "cameras.launch.py", f"params:={local}"]
    return NodeProcess([*command, *arguments], env=env)


def test_the_launch_runs_with_every_camera_offline(ros, tmp_path):
    launch = launch_two_cameras(tmp_path)
    probe = Probe("cameras_launch_probe")
    probe.listen("cameras/tiled/compressed", CompressedImage, qos_profile_sensor_data)
    try:
        with ros.running(probe):
            probe.wait_for_messages("cameras/tiled/compressed", 5, timeout=30)
            wanted = {"camera_driver_cam1", "camera_driver_cam2", "camera_tiler", "camera_servo"}
            wait_for(lambda: wanted <= set(probe.get_node_names()), 20, "all nodes")
            assert "camera_driver_cam3" not in probe.get_node_names()
            assert "camera_viewer" not in probe.get_node_names()  # gui is false unless asked
    finally:
        assert_clean_exit(launch.stop(), launch.output())
    assert ConfigFiles().path("cameras/cameras.yaml").is_file()


def test_hw_decode_of_the_launch_reaches_every_driver(ros, tmp_path):
    # no Jetson here: the pipeline does not open, and the driver keeps running and retrying
    launch = launch_two_cameras(tmp_path, "hw_decode:=true")
    probe = Probe("cameras_decode_probe")
    try:
        with ros.running(probe):
            for camera in ("cam1", "cam2"):
                request = GetParameters.Request(names=["hw_decode"])
                service = f"camera_driver_{camera}/get_parameters"
                answer = probe.call(GetParameters, service, request, timeout=30)
                assert answer.values[0].bool_value
    finally:
        assert_clean_exit(launch.stop(), launch.output())


def test_an_unknown_hw_decode_value_stops_the_launch(ros, tmp_path):
    with launch_two_cameras(tmp_path, "hw_decode:=yes") as launch:
        assert launch.wait_exit(30) not in (None, 0), launch.output()
        assert "give true or false" in launch.output()


def test_gui_is_off_unless_asked():
    shown = subprocess.run(
        ["ros2", "launch", "rover_cameras", "cameras.launch.py", "--show-args"],
        capture_output=True,
        text=True,
        check=True,
    ).stdout
    gui = shown.split("'gui':")[1]
    assert "(default: 'false')" in gui.split("'hw_decode'")[0].split("'late_params'")[0]


def test_an_unknown_gui_value_stops_the_launch(tmp_path):
    with launch_two_cameras(tmp_path, "gui:=yes") as launch:
        assert launch.wait_exit(30) not in (None, 0), launch.output()
        assert "gui:=yes: give true or false" in launch.output()


def test_a_viewer_without_a_screen_leaves_the_cameras_running(ros, tmp_path):
    launch = launch_two_cameras(tmp_path, "gui:=true", env=NO_SCREEN)
    probe = Probe("cameras_gui_probe")
    probe.listen("cameras/tiled/compressed", CompressedImage, qos_profile_sensor_data)
    try:
        with ros.running(probe):
            probe.wait_for_messages("cameras/tiled/compressed", 5, timeout=30)
            wait_for(lambda: "needs a display" in launch.output(), 20, "the viewer's message")
            probe.wait_for_messages("cameras/tiled/compressed", 10, timeout=30)
            assert "camera_viewer" not in probe.get_node_names()
            assert launch.alive()
    finally:
        output = launch.output()
        assert_clean_exit(launch.stop(), output)
    assert output.count("camera_viewer: the camera viewer needs a display") == 1  # not restarted


def test_the_viewer_launch_alone_says_when_there_is_no_screen():
    command = ["ros2", "launch", "rover_cameras", "camera_viewer.launch.py"]
    with NodeProcess(command, env=NO_SCREEN) as launch:
        assert launch.wait_exit(30) is not None, launch.output()  # launch ends with its one node
        assert "needs a display" in launch.output()
        assert "Traceback" not in launch.output()
