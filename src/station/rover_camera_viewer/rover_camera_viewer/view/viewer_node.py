"""Base station: show the composited feed, send clicks and arrow keys back to the rover.

Click a camera to show it large, click the large view to return to the grid. Digit keys 1 to 9 pick
the camera the arrow keys turn. q or Esc quits.
"""

import time

import cv2
import numpy as np
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rover_msgs.action import JogCameraServo
from rover_msgs.srv import SelectCameraMode
from rover_node_kit.image.jpeg import JpegCodec
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.node.service_call import ServiceCall
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Int32, String

from rover_camera_viewer.view.keys import ARROWS, KeyMap
from rover_camera_viewer.view.window import CvWindow

SOURCE = "config/viewer.yaml"


class QuitRequested(Exception):
    """The person closed the viewer."""


class ViewerNode(Node):
    def __init__(self, make_window=CvWindow, **node_kwargs):
        super().__init__("camera_viewer", **node_kwargs)
        settings = RequiredSettings(self, SOURCE)
        self.jog_step = float(settings.read("jog_step"))  # rad
        rate = float(settings.read("display_rate"))
        self.stale_after = float(settings.read("stale_after"))
        title = str(settings.read("window_name"))
        self.keys = KeyMap({d: int(settings.read(f"arrow_{d}_code")) for d in ARROWS})
        numbers = ["jog_step", "display_rate", "stale_after"]
        NodeParameters.guard(self, numbers, positive=numbers, fixed=numbers)

        self.picture, self.picture_at = None, 0.0
        self.names, self.mode, self.target = [], 0, 0
        self.unknown_keys = set()
        self.create_subscription(
            CompressedImage, "cameras/tiled/compressed", self.on_picture, qos_profile_sensor_data
        )
        self.create_subscription(String, "cameras/tiled/names", self.on_names, LATCHED)
        self.create_subscription(Int32, "cameras/tiled/mode", self.on_mode, LATCHED)
        self.select = ServiceCall(self, SelectCameraMode, "cameras/select_mode", "camera mode")
        self.jog = ActionClient(self, JogCameraServo, "cameras/jog_servo")
        self.window = make_window(title, self.on_click)
        self.create_timer(1.0 / rate, self.redraw, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_picture(self, msg):
        picture = JpegCodec.decode(msg.data)
        if picture is not None:
            self.picture, self.picture_at = picture, time.monotonic()

    def on_names(self, msg):
        self.names = msg.data.split(",") if msg.data else []
        self.target = min(self.target, max(len(self.names) - 1, 0))

    def on_mode(self, msg):
        self.mode = msg.data

    def on_click(self, x_norm, y_norm):
        if self.picture is not None:
            self.select.send(SelectCameraMode.Request(x_norm=x_norm, y_norm=y_norm), "click")

    def send_jog(self, servo, sign):
        if not self.names or not self.jog.server_is_ready():
            self.get_logger().warn("servo control is not reachable, key ignored")
            return
        goal = JogCameraServo.Goal(
            camera=self.names[self.target], servo=servo, delta=sign * self.jog_step
        )
        self.jog.send_goal_async(goal).add_done_callback(self.on_goal)

    def on_goal(self, future):
        handle = future.result()
        if handle.accepted:
            handle.get_result_async().add_done_callback(self.on_result)

    def on_result(self, future):
        result = future.result().result
        if not result.success:
            self.get_logger().warn(f"jog failed: {result.message}", throttle_duration_sec=1.0)

    def on_key(self, code):
        key = self.keys.read(code)
        if key is None:
            return
        if key.kind == "quit":
            raise QuitRequested
        if key.kind == "jog":
            self.send_jog(*key.value)
        elif key.kind == "select" and key.value < len(self.names):
            self.target = key.value
        elif key.kind == "unknown" and code not in self.unknown_keys:
            self.unknown_keys.add(code)
            self.get_logger().warn(
                f"unknown key code {code}: if it was an arrow key, set arrow_<direction>_code"
            )

    def status(self):
        """The line written over the picture."""
        if self.picture is None:
            return "waiting for the rover"
        if time.monotonic() - self.picture_at > self.stale_after:
            return "NO LINK: this picture is old"
        shown = self.names[self.mode - 1] if 0 < self.mode <= len(self.names) else "grid"
        turning = self.names[self.target] if self.names else "-"
        return f"view: {shown} | arrows turn: {turning}"

    def redraw(self):
        empty = np.zeros((540, 960, 3), dtype=np.uint8)
        picture = (self.picture if self.picture is not None else empty).copy()
        text = self.status()
        cv2.putText(picture, text, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
        cv2.putText(picture, text, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
        code = self.window.show(picture)
        if code != -1:
            self.on_key(code)
        if self.window.closed():
            raise QuitRequested

    def destroy_node(self):
        self.window.close()
        super().destroy_node()


def main():
    try:
        NodeProcess.run(ViewerNode)
    except QuitRequested:
        pass
