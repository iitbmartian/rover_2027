"""red_zone: finds red no-go zones (IRC 2027 contaminated areas) in the camera image.

Start it through launch/red_zone.launch.py, which maps the placeholders to the names in
config/names.yaml; every value is in config/red_zone.yaml.

The node is a perception source only: it commands nothing. It keeps the newest colour image and
processes it at process_rate. Until a calibration on safe soil is done it publishes nothing. A
calibration runs at start when calibration.at_start is set, and on every call of the calibrate
service (std_srvs/Trigger), such as during the Recon stage with the camera on clean soil.

Each processed frame gives:
  zone_points    sensor_msgs/PointCloud2, the confirmed red cells in 3D in the camera optical
                 frame, empty when none; nothing when no fresh registered depth is at hand
  zone_overlay   sensor_msgs/Image (bgr8), the frame with the cells drawn, for the operator
"""

from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rover_node_kit.node.parameters import RequiredSettings
from rover_node_kit.node.runner import NodeProcess
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_srvs.srv import Trigger

from rover_perception.red_zone.calibration_pass import CalibrationPass
from rover_perception.red_zone.camera_frames import CameraFrames
from rover_perception.red_zone.detector_settings import (
    CalibrationSettings,
    DetectorSettings,
    PointSettings,
    SettingsReader,
)
from rover_perception.red_zone.red_zone_detector import RedZoneDetector
from rover_perception.red_zone.soil_features import SoilFeatures
from rover_perception.red_zone.zone_overlay import ZoneOverlay
from rover_perception.red_zone.zone_points import Intrinsics, ZonePoints

SOURCE = "rover_perception/config/red_zone.yaml"
TOPICS = ("color_image", "depth_image", "camera_info", "zone_points", "zone_overlay")


class RedZoneNode(Node):
    """Example:
    node = RedZoneNode(parameter_overrides=[...])  # every value of config/red_zone.yaml
    """

    def __init__(self, **node_kwargs):
        super().__init__("red_zone", **node_kwargs)
        read = RequiredSettings(self, SOURCE).read
        settings = SettingsReader(read)
        detector_settings = settings.fill(DetectorSettings, "detector")
        self._calibration_settings = settings.fill(CalibrationSettings, "calibration")
        point_settings = settings.fill(PointSettings, "points")
        rate = read("process_rate")
        if isinstance(rate, bool) or not isinstance(rate, (int, float)) or not rate > 0:
            raise ValueError(f"parameter process_rate must be above 0 Hz: set it in {SOURCE}")

        self._detector = RedZoneDetector(detector_settings)
        self._overlay = ZoneOverlay(detector_settings, SoilFeatures(detector_settings).resize)
        self._points = ZonePoints(point_settings)
        self._depth_max_age = point_settings.depth_max_age
        self._frames = CameraFrames(CvBridge(), point_settings.millimetres)
        self._calibration = CalibrationPass(self._calibration_settings)
        self._color = None  # newest colour message
        self._done = None  # the colour message processed last
        self._depth = None
        self._intrinsics = None

        qos = {name: self._qos(read, name) for name in TOPICS}
        self.create_subscription(Image, "color_image", self.on_color, qos["color_image"])
        self.create_subscription(Image, "depth_image", self.on_depth, qos["depth_image"])
        self.create_subscription(CameraInfo, "camera_info", self.on_info, qos["camera_info"])
        self._points_pub = self.create_publisher(PointCloud2, "zone_points", qos["zone_points"])
        self._overlay_pub = self.create_publisher(Image, "zone_overlay", qos["zone_overlay"])
        self.create_service(Trigger, "calibrate", self.on_calibrate)
        self.create_timer(1.0 / float(rate), self.process)
        if self._calibration_settings.at_start:
            self._calibration.start()
        self.get_logger().info(
            "red zone detector up, "
            + ("calibrating on the first frames" if self._calibration.collecting else
               "waiting for a calibrate call")
        )  # fmt: skip

    @staticmethod
    def _qos(read, name):
        prefix = f"qos.{name}"
        words = {"reliability": ReliabilityPolicy, "durability": DurabilityPolicy}
        policies = {}
        for key, kind in words.items():
            word = str(read(f"{prefix}.{key}"))
            try:
                policies[key] = kind[word.upper()]
            except KeyError:
                raise ValueError(f"parameter {prefix}.{key} is unknown: {word}") from None
        depth = read(f"{prefix}.depth")
        if isinstance(depth, bool) or not isinstance(depth, int) or depth < 1:
            raise ValueError(f"parameter {prefix}.depth must be a whole number above 0")
        return QoSProfile(depth=depth, **policies)

    @property
    def calibrated(self):
        return self._detector.calibrated

    def on_calibrate(self, _request, response):
        """Start a calibration pass on the next frames."""
        self._calibration.start()
        n = self._calibration_settings.frames
        response.success = True
        response.message = f"calibrating on the next {n} frames, keep the camera on safe soil"
        self.get_logger().info(response.message)
        return response

    def on_color(self, msg):
        self._color = msg
        if not self._calibration.collecting:
            return
        frames = self._calibration.offer(self._frames.color(msg))
        if frames is not None:
            s = self._calibration_settings
            ms = self._detector.calibrate(frames, s.region, s.pixel_samples)
            colour = self._detector.model.colour
            self.get_logger().info(
                f"calibrated on {len(frames)} frames in {ms:.0f} ms, {colour.samples} soil "
                f"patches, soil a* {colour.a.median:.1f}, hue {colour.hue.median:.0f} deg"
            )

    def on_depth(self, msg):
        self._depth = msg

    def on_info(self, msg):
        intrinsics = Intrinsics.from_k(msg.k, msg.width, msg.height)
        self._intrinsics = intrinsics if intrinsics.valid else None

    def process(self):
        """Detect on the newest colour frame and publish what was found."""
        msg = self._color
        if msg is None or msg is self._done or not self.calibrated:
            return
        self._done = msg
        frame = self._frames.color(msg)
        result = self._detector.process(frame, CameraFrames.seconds(msg.header.stamp))
        if result.refit:
            self.get_logger().debug("soil model refitted from the strip")
        depth = self._fresh_depth(msg)
        if depth is not None and self._intrinsics is not None:
            xyz = self._points.of(result, self._intrinsics, depth)
            cloud = point_cloud2.create_cloud_xyz32(msg.header, xyz)
            self._points_pub.publish(cloud)
        if self._overlay_pub.get_subscription_count() > 0:
            drawn = self._overlay.draw(frame, result)
            self._overlay_pub.publish(self._frames.message(drawn, msg.header))

    def _fresh_depth(self, color):
        """The depth image in m taken within depth_max_age of the colour frame, or None."""
        if self._depth is None:
            return None
        seconds = CameraFrames.seconds
        gap = abs(seconds(color.header.stamp) - seconds(self._depth.header.stamp))
        if gap > self._depth_max_age:
            return None
        return self._frames.depth(self._depth)


def main():
    """ros2 launch rover_perception red_zone.launch.py"""
    NodeProcess.run(RedZoneNode)
