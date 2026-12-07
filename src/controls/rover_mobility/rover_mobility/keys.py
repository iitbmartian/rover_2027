"""Keyboard driving from the operator dashboard.

The browser does no driving maths. While W, A, S or D are held it sends them on teleop/keys, and this node
turns them into cmd_vel with core.TeleopCore, so they drive exactly like window.py. It runs on the base
station, not on the rover.

teleop/keys is a sensor_msgs/Joy: axes [forward, left, speed scale], buttons [boost]. All zero, or nothing
for key_timeout, means released: one zero cmd_vel is sent and then nothing, so that another source of
cmd_vel is not talked over. teleop/mode (std_msgs/String) asks for a steering mode; it is announced on
mobility/steer_mode like the other teleops do.
"""

import math
import time

from geometry_msgs.msg import Twist
from rover_ros_utils.qos import LATCHED
from rover_ros_utils.runner import run_node
from sensor_msgs.msg import Joy
from std_msgs.msg import String

from rover_mobility.core import MIN_SCALE, MODE_KEYS, TeleopCore


class TeleopKeys(TeleopCore):
    def __init__(self):
        super().__init__("teleop_keys", speed_scale=0.5)
        self.declare_parameter("key_timeout", 0.3)  # s without teleop/keys that means released
        self.held = None  # (fwd, turn, boost), None: nothing held
        self.heard = 0.0
        self.blocked = False  # keys held through a stop or release are ignored until let go
        self.driving = False
        self.create_subscription(Joy, "teleop/keys", self._on_keys, 10)
        self.create_subscription(String, "teleop/mode", self._on_mode_request, 10)
        # follow a mode chosen at any other teleop, since the keys mean different things in each
        self.create_subscription(String, "mobility/steer_mode", self._on_mode, LATCHED)
        self.create_timer(self.dt, self._tick)

    def _on_keys(self, msg: Joy):
        if len(msg.axes) < 3 or not all(math.isfinite(a) for a in msg.axes[:3]):
            return
        fwd, turn, scale = (float(a) for a in msg.axes[:3])
        now = time.monotonic()
        if now - self.heard > self.get_parameter("key_timeout").value:
            self.blocked = False
        self.heard = now
        self.scale = max(MIN_SCALE, min(1.0, scale))
        if fwd == 0.0 and turn == 0.0:
            self.held, self.blocked = None, False
        elif not self.blocked:
            boost = bool(msg.buttons and msg.buttons[0])
            self.held = (max(-1.0, min(1.0, fwd)), max(-1.0, min(1.0, turn)), boost)

    def _on_mode_request(self, msg: String):
        if msg.data in MODE_KEYS.values():
            self.set_mode(msg.data)

    def _on_mode(self, msg: String):
        if msg.data in MODE_KEYS.values():
            self.mode = msg.data

    def estop_changed(self):
        self.blocked = self.blocked or self.held is not None
        self.held = None

    def _tick(self):
        if time.monotonic() - self.heard > self.get_parameter("key_timeout").value:
            self.held = None
        if self.held:
            self.drive(*self.held)
            self.driving = True
        elif self.driving:
            self.send(Twist())
            self.driving = False


def main():
    run_node(TeleopKeys, on_exit=lambda node: node.send(Twist()))


if __name__ == "__main__":
    main()
