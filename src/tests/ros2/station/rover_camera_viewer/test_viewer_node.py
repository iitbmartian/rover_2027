"""The viewer with a fake window and a fake rover."""

from pathlib import Path

import numpy as np
import pytest
from ament_index_python.packages import get_package_share_directory
from rclpy.action import ActionServer
from rclpy.qos import qos_profile_sensor_data
from rover_camera_viewer.view.viewer_node import QuitRequested, ViewerNode
from rover_msgs.action import JogCameraServo
from rover_msgs.srv import SelectCameraMode
from rover_node_kit.image.jpeg import JpegCodec
from rover_node_kit.node.qos import LATCHED
from rover_test_utils import (
    Probe,
    contract_problems,
    file_overrides,
    load_contract,
    unknown_parameters,
    wait_for,
    yaml_parameters,
)
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Int32, String

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_camera_viewer"))
FILE = SHARE / "config" / "viewer.yaml"


class Window:
    def __init__(self, title, on_click):
        self.click, self.keys, self.shown, self.gone = on_click, [], 0, False

    def show(self, picture):
        self.shown += 1
        return self.keys.pop(0) if self.keys else -1

    def closed(self):
        return self.gone

    def close(self):
        pass


def viewer(**values):
    return ViewerNode(
        make_window=Window, parameter_overrides=file_overrides("camera_viewer", FILE, **values)
    )


def rover():
    """A probe that publishes what the tiler does and serves what the viewer calls."""
    probe = Probe("fake_rover")
    clicks, goals = [], []

    def select(request, response):
        clicks.append((request.x_norm, request.y_norm))
        response.success = True
        return response

    def execute(handle):
        goals.append(handle.request)
        handle.abort()
        return JogCameraServo.Result(success=False, message="test says no")

    probe.create_service(SelectCameraMode, "cameras/select_mode", select)
    probe.server = ActionServer(probe, JogCameraServo, "cameras/jog_servo", execute)
    probe.names = probe.create_publisher(String, "cameras/tiled/names", LATCHED)
    probe.mode = probe.create_publisher(Int32, "cameras/tiled/mode", LATCHED)
    probe.picture = probe.create_publisher(
        CompressedImage, "cameras/tiled/compressed", qos_profile_sensor_data
    )
    return probe, clicks, goals


def test_clicks_and_keys_reach_the_rover(ros):
    probe, clicks, goals = rover()
    node = viewer()
    with ros.running(probe, node):
        probe.names.publish(String(data="cam1,cam2"))
        probe.mode.publish(Int32(data=2))
        picture = JpegCodec.encode(np.zeros((90, 160, 3), np.uint8), 80)

        def arrived():
            probe.picture.publish(CompressedImage(format="jpeg", data=picture))
            return node.picture is not None and node.names and node.mode == 2

        wait_for(arrived, 8, "the feed")
        assert node.status() == "view: cam2 | arrows turn: cam1"
        wait_for(lambda: node.select.client.service_is_ready(), 5, "the service")
        node.window.click(0.25, 0.75)
        wait_for(lambda: clicks == [(0.25, 0.75)], 5, "the click")
        wait_for(node.jog.server_is_ready, 5, "the action")
        node.window.keys = [ord("2"), 65361]
        wait_for(lambda: goals, 5, "the jog")
        assert (goals[0].camera, goals[0].servo) == ("cam2", JogCameraServo.Goal.PAN)
        assert goals[0].delta == pytest.approx(-node.jog_step)


def test_an_old_picture_is_marked_and_no_picture_says_so(ros):
    node = viewer(stale_after=0.1)
    assert node.status() == "waiting for the rover"
    node.picture, node.picture_at = np.zeros((9, 16, 3), np.uint8), -100.0
    assert node.status().startswith("NO LINK")
    node.destroy_node()


def test_q_and_closing_the_window_quit(ros):
    node = viewer()
    with pytest.raises(QuitRequested):
        node.on_key(ord("q"))
    node.window.gone = True
    with pytest.raises(QuitRequested):
        node.redraw()
    node.on_key(ord("x"))  # nothing
    node.on_key(70000)  # logged once
    node.on_key(65361)  # no rover: warned, nothing sent
    node.destroy_node()


def test_the_node_matches_the_contract_and_the_file(ros):
    watcher, node = Probe("contract_watcher"), viewer()
    assert unknown_parameters(node, yaml_parameters(FILE, "camera_viewer")) == []
    with ros.running(watcher, node):
        contract = load_contract(SHARE / "contract.yaml")
        assert contract_problems(watcher, contract, ["camera_viewer"]) == []
