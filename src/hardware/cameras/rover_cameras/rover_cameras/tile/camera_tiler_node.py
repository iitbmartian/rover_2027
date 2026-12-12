"""Compose all cameras into one picture, the only image that crosses the radio.

It owns the camera mode. The viewer sends a click to cameras/select_mode and this node maps it onto
the picture it is drawing. The picture is published at a steady rate whatever the cameras do.
"""

import functools
import time

from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rover_msgs.srv import SelectCameraMode
from rover_node_kit.image.jpeg import JpegCodec
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.node.runner import NodeProcess
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Int32, String

from rover_cameras.tile.compose import Composer
from rover_cameras.tile.latest_frames import LatestFrames
from rover_cameras.tile.layout import Layout, TileSizes

SOURCE = "config/cameras.yaml"
SIZES = ("tile_width", "tile_height", "main_width", "main_height", "thumb_min_height")


class CameraTilerNode(Node):
    def __init__(self, **node_kwargs):
        super().__init__("camera_tiler", **node_kwargs)
        settings = RequiredSettings(self, SOURCE)
        self.names = list(settings.read("camera_names"))
        sizes = TileSizes(**{name: int(settings.read(name)) for name in SIZES})
        rate = float(settings.read("output_rate"))
        stale_after = float(settings.read("stale_after"))
        self.quality = int(settings.read("output_quality"))
        numbers = [*SIZES, "output_rate", "stale_after", "output_quality"]
        NodeParameters.guard(self, numbers, positive=numbers, fixed=numbers)

        self.layout = Layout(len(self.names), sizes)
        self.composer = Composer(self.layout, self.names)
        self.frames = LatestFrames(len(self.names), stale_after)
        self.decoded = [(None, None)] * len(self.names)  # (bytes, image), decoded once
        self.mode = 0

        self.publisher = self.create_publisher(
            CompressedImage, "cameras/tiled/compressed", qos_profile_sensor_data
        )
        self.mode_publisher = self.create_publisher(Int32, "cameras/tiled/mode", LATCHED)
        self.names_publisher = self.create_publisher(String, "cameras/tiled/names", LATCHED)
        # names have no comma, so no message format is needed for the list
        self.names_publisher.publish(String(data=",".join(self.names)))
        self.mode_publisher.publish(Int32(data=self.mode))
        for index, name in enumerate(self.names):
            self.create_subscription(
                CompressedImage,
                f"cameras/{name}/compressed",
                functools.partial(self.on_frame, index),
                qos_profile_sensor_data,
            )
        self.create_service(SelectCameraMode, "cameras/select_mode", self.on_select)
        self.create_timer(1.0 / rate, self.publish, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_frame(self, index, msg):
        self.frames.put(index, bytes(msg.data), time.monotonic())

    def images(self):
        images = []
        for index, data in enumerate(self.frames.current(time.monotonic())):
            if data is None:
                images.append(None)
                continue
            if self.decoded[index][0] is not data:
                self.decoded[index] = (data, JpegCodec.decode(data))
            images.append(self.decoded[index][1])
        return images

    def publish(self):
        picture = self.composer.draw(self.images(), self.mode)
        msg = CompressedImage(format="jpeg", data=JpegCodec.encode(picture, self.quality))
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "tiled"
        self.publisher.publish(msg)

    def on_select(self, request, response):
        mode = self.layout.click(self.mode, request.x_norm, request.y_norm)
        response.success = mode is not None
        if mode is not None and mode != self.mode:
            self.mode = mode
            self.mode_publisher.publish(Int32(data=mode))
        response.mode = self.mode
        response.camera = self.names[self.mode - 1] if self.mode else ""
        response.message = "ok" if response.success else "the click missed every camera"
        return response


def main():
    NodeProcess.run(CameraTilerNode)
