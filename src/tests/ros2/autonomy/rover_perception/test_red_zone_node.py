"""The red_zone node with its files: every key declared, the contract, calibration and output."""

from pathlib import Path

import cv2
import numpy as np
import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rover_perception.red_zone.red_zone_node import RedZoneNode
from rover_test_utils import (
    Probe,
    contract_problems,
    load_contract,
    unknown_parameters,
    wait_for,
    yaml_parameters,
)
from rover_test_utils.params import file_overrides
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_srvs.srv import Trigger

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_perception"))
PARAMS = SHARE / "config" / "red_zone.yaml"
NAMES = yaml.safe_load((SHARE / "config" / "names.yaml").read_text())["red_zone"]
SENSOR = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
H, W = 480, 640


def remaps():
    """The remaps red_zone.launch.py makes, for a node in this process."""
    args = ["--ros-args"]
    for placeholder, name in NAMES.items():
        args += ["-r", f"{placeholder}:={name}"]
    return args


def make_node(**values):
    overrides = file_overrides("red_zone", PARAMS, **values)
    return RedZoneNode(parameter_overrides=overrides, cli_args=remaps())


class Camera:
    """A fake camera: colour frames of soil, red when asked, with registered depth and info."""

    def __init__(self, probe, depth_dtype=np.float32):
        self._probe = probe
        self._bridge = CvBridge()
        self._rng = np.random.default_rng(0)
        self._dtype = depth_dtype
        self.red = False
        self._color = probe.create_publisher(Image, NAMES["color_image"], SENSOR)
        self._depth = probe.create_publisher(Image, NAMES["depth_image"], SENSOR)
        self._info = probe.create_publisher(CameraInfo, NAMES["camera_info"], SENSOR)
        probe.create_timer(1.0 / 30.0, self.send)

    def frame(self):
        base = np.empty((H, W, 3), np.float32)
        base[:] = (70, 110, 150)
        base += self._rng.normal(0, 12, (H, W, 1)) + self._rng.normal(0, 4, (H, W, 3))
        frame = np.clip(base, 0, 255).astype(np.uint8)
        if self.red:
            cv2.circle(frame, (320, 360), 40, (30, 30, 200), -1)
        return frame

    def send(self):
        stamp = self._probe.get_clock().now().to_msg()
        color = self._bridge.cv2_to_imgmsg(self.frame(), encoding="bgr8")
        if self._dtype == np.uint16:
            depth = self._bridge.cv2_to_imgmsg(np.full((H, W), 2000, np.uint16), "16UC1")
        else:
            depth = self._bridge.cv2_to_imgmsg(np.full((H, W), 2.0, np.float32), "32FC1")
        info = CameraInfo(width=W, height=H)
        info.k = [500.0, 0.0, 320.0, 0.0, 500.0, 240.0, 0.0, 0.0, 1.0]
        for msg in (color, depth, info):
            msg.header.stamp = stamp
            msg.header.frame_id = "camera_optical_frame"
        self._color.publish(color)
        self._depth.publish(depth)
        self._info.publish(info)


def points(msg):
    return point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z"))


def test_every_key_of_the_parameter_file_is_declared(ros):
    node = make_node()
    try:
        assert unknown_parameters(node, yaml_parameters(PARAMS, "red_zone")) == []
    finally:
        node.destroy_node()


@pytest.mark.parametrize("name", ["process_rate", "detector.z_a", "qos.zone_points.depth"])
def test_a_missing_value_stops_the_node_by_name(ros, name):
    values = yaml_parameters(PARAMS, "red_zone")
    del values[name]
    overrides = [Parameter(k, value=v) for k, v in values.items()]
    with pytest.raises(ValueError, match=name):
        RedZoneNode(parameter_overrides=overrides)


@pytest.mark.parametrize(
    "values, message",
    [
        ({"process_rate": 0.0}, "process_rate"),
        ({"qos.color_image.reliability": "sometimes"}, "qos.color_image.reliability"),
        ({"qos.color_image.depth": 0}, "qos.color_image.depth"),
        ({"detector.roi_top": 2.0}, "roi_top"),
    ],
)
def test_a_bad_value_stops_the_node_by_name(ros, values, message):
    with pytest.raises(ValueError, match=message):
        make_node(**values)


def test_the_node_matches_the_contract(ros):
    watcher, node = Probe("contract_watcher"), make_node()
    contract = load_contract(SHARE / "contract.yaml")
    with ros.running(watcher, node):
        assert contract_problems(watcher, contract, [node.get_name()], timeout=10) == []


@pytest.mark.limit(60)
@pytest.mark.parametrize("depth_dtype", [np.float32, np.uint16])
def test_after_a_calibration_red_is_published_as_points_and_overlay(ros, depth_dtype):
    probe, node = Probe("camera_probe"), make_node()
    camera = Camera(probe, depth_dtype)
    probe.listen(NAMES["zone_points"], PointCloud2, SENSOR)
    probe.listen(NAMES["zone_overlay"], Image, SENSOR)
    with ros.running(probe, node):
        assert not node.calibrated  # calibration.at_start is false in the file
        answer = probe.call(Trigger, NAMES["calibrate"], Trigger.Request())
        assert answer.success, answer.message
        wait_for(lambda: node.calibrated, 20.0, "the calibration")

        clean = probe.wait_for_messages(NAMES["zone_points"], 3, timeout=10.0)
        assert all(points(m).shape == (0, 3) for m in clean[-3:])

        camera.red = True
        wait_for(
            lambda: points(probe.messages(NAMES["zone_points"], last=1)[0]).shape[0] > 0,
            10.0,
            "points of the red object",
        )
        cloud = probe.messages(NAMES["zone_points"], last=1)[0]
        assert cloud.header.frame_id == "camera_optical_frame"
        xyz = points(cloud)
        assert np.allclose(xyz[:, 2], 2.0)
        assert xyz[:, 1].mean() == pytest.approx((360 - 240) * 2.0 / 500.0, abs=0.05)

        overlay = probe.wait_for_messages(NAMES["zone_overlay"], 1)[-1]
        assert (overlay.encoding, overlay.width) == ("bgr8", 640)


@pytest.mark.limit(60)
def test_without_fresh_depth_no_points_are_published(ros):
    probe, node = Probe("camera_probe"), make_node(**{"calibration.at_start": True})
    bridge = CvBridge()
    color = probe.create_publisher(Image, NAMES["color_image"], SENSOR)
    probe.listen(NAMES["zone_overlay"], Image, SENSOR)
    probe.listen(NAMES["zone_points"], PointCloud2, SENSOR)
    rng = np.random.default_rng(0)

    def send():
        frame = np.clip(rng.normal(110, 12, (H, W, 3)), 0, 255).astype(np.uint8)
        msg = bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        msg.header.stamp = probe.get_clock().now().to_msg()
        color.publish(msg)

    probe.create_timer(1.0 / 30.0, send)
    with ros.running(probe, node):
        wait_for(lambda: node.calibrated, 20.0, "the calibration at start")
        probe.wait_for_messages(NAMES["zone_overlay"], 3)
        assert probe.count(NAMES["zone_points"]) == 0
