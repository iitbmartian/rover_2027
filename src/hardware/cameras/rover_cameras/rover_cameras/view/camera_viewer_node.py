"""A window with the composited picture of the cameras, for the base station or a laptop.

It shows cameras/tiled/compressed as it is: the tiler draws the grid and the large view. A click
goes to cameras/select_mode, the arrow keys turn the servos of the target camera through
cameras/jog_servo, and the digits 1 to 9 pick that target. Nothing here moves a servo by more
than one key press: camera_servo steps and refuses as its own rules say.
"""

import math
import time

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rover_msgs.action import JogCameraServo
from rover_msgs.srv import SelectCameraMode
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.node.runner import NodeProcess
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Int32, String

from rover_cameras.jpeg import JpegCodec
from rover_cameras.view.caption import Caption
from rover_cameras.view.keys import ArrowCodes, Jog, KeyMap, Quit, Target, Unknown
from rover_cameras.view.window import NoDisplayError, OpenCvWindow

SOURCE = "configs/cameras/cameras.yaml"
NUMBERS = ("display_rate", "jog_step_deg", "stale_after", "empty_width", "empty_height")


class CameraViewerNode(Node):
    """make_window(title) gives the window, on_quit() is called once when the operator quits."""

    def __init__(self, make_window=OpenCvWindow, on_quit=None, **node_kwargs):
        super().__init__("camera_viewer", **node_kwargs)
        settings = RequiredSettings(self, SOURCE)
        title = str(settings.read("window_name"))
        rate = float(settings.read("display_rate"))
        self.step = math.radians(float(settings.read("jog_step_deg")))
        stale_after = float(settings.read("stale_after"))
        size = (int(settings.read("empty_height")), int(settings.read("empty_width")))
        arrow_names = ("left", "right", "up", "down")
        arrows = ArrowCodes(**{n: int(settings.read(f"arrow_keys.{n}")) for n in arrow_names})
        NodeParameters.guard(self, NUMBERS, positive=NUMBERS, fixed=NUMBERS)

        self.keys = KeyMap(arrows)
        self.caption = Caption(stale_after)
        self.empty = np.zeros((*size, 3), dtype=np.uint8)
        self.on_quit = on_quit
        self.quit_asked = False
        self.names = []
        self.mode = 0
        self.target = 0
        self.picture = None  # (bytes, image or None), decoded once
        self.picture_at = None
        self.jog_busy = False  # one jog at a time: camera_servo refuses a second one anyway
        self.unknown_keys = set()

        self.create_subscription(
            CompressedImage, "cameras/tiled/compressed", self.on_picture, qos_profile_sensor_data
        )
        self.create_subscription(String, "cameras/tiled/names", self.on_names, LATCHED)
        self.create_subscription(Int32, "cameras/tiled/mode", self.on_mode, LATCHED)
        self.select_client = self.create_client(SelectCameraMode, "cameras/select_mode")
        self.jog_client = ActionClient(self, JogCameraServo, "cameras/jog_servo")

        self.window = make_window(title)
        self.window.on_click(self.on_click)
        self.redraw()
        self.create_timer(1.0 / rate, self.redraw, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_picture(self, msg):
        self.picture = (bytes(msg.data), None)
        self.picture_at = time.monotonic()

    def on_names(self, msg):
        self.names = [name for name in msg.data.split(",") if name]
        self.target = min(self.target, max(len(self.names) - 1, 0))

    def on_mode(self, msg):
        self.mode = msg.data

    def image(self):
        """The latest picture decoded, or the empty one while there is none."""
        if self.picture is None:
            return self.empty
        data, image = self.picture
        if image is None:
            image = JpegCodec.decode(data)
            if image is None:
                self.get_logger().warning("a picture of cameras/tiled/compressed is not a JPEG")
                image = self.empty
            self.picture = (data, image)
        return image

    def redraw(self):
        age = None if self.picture_at is None else time.monotonic() - self.picture_at
        text = self.caption.text(self.names, self.mode, self.target, age)
        self.window.show(self.image(), text)
        self.obey(self.keys.read(self.window.poll_key()))
        if not self.window.is_open():
            self.obey(Quit())

    def obey(self, command):
        if isinstance(command, Jog):
            self.jog(command)
        elif isinstance(command, Target):
            if command.index < len(self.names):
                self.target = command.index
                self.get_logger().info(f"the arrow keys turn {self.names[self.target]}")
        elif isinstance(command, Unknown):
            self.unknown(command.code)
        elif isinstance(command, Quit) and not self.quit_asked:
            self.quit_asked = True
            if self.on_quit:
                self.on_quit()

    def unknown(self, code):
        if code not in self.unknown_keys:
            self.unknown_keys.add(code)
            self.get_logger().warning(
                f"key code {code} is none that is used. If it was an arrow key, put the code "
                "under arrow_keys in configs/cameras/cameras.yaml"
            )

    def on_click(self, x_norm, y_norm):
        if self.picture_at is None:
            return
        if not self.select_client.service_is_ready():
            self.get_logger().warning("cameras/select_mode is not there yet, the click is lost")
            return
        request = SelectCameraMode.Request(x_norm=float(x_norm), y_norm=float(y_norm))
        self.select_client.call_async(request).add_done_callback(self.on_selected)

    def on_selected(self, future):
        if future.exception() is not None:
            self.get_logger().warning(f"select_mode failed: {future.exception()}")

    def jog(self, command):
        if self.jog_busy or not self.names:
            return
        if not self.jog_client.server_is_ready():
            self.get_logger().warning("cameras/jog_servo is not there yet, the key is lost")
            return
        servo = getattr(JogCameraServo.Goal, command.servo.upper())
        goal = JogCameraServo.Goal(
            camera=self.names[self.target], servo=servo, delta=float(command.sign * self.step)
        )
        self.jog_busy = True
        self.jog_client.send_goal_async(goal).add_done_callback(self.on_jog_answer)

    def on_jog_answer(self, future):
        if future.exception() is not None or not future.result().accepted:
            self.jog_busy = False
            self.get_logger().warning("the jog was not accepted")
            return
        future.result().get_result_async().add_done_callback(self.on_jog_result)

    def on_jog_result(self, future):
        self.jog_busy = False
        if future.exception() is not None:
            self.get_logger().warning(f"the jog failed: {future.exception()}")
        elif not future.result().result.success:
            self.get_logger().warning(f"the jog failed: {future.result().result.message}")

    def destroy_node(self):
        self.window.close()
        super().destroy_node()


def main():
    try:
        NodeProcess.run(lambda: CameraViewerNode(on_quit=rclpy.try_shutdown))
    except NoDisplayError as error:
        raise SystemExit(f"camera_viewer: {error}") from None
