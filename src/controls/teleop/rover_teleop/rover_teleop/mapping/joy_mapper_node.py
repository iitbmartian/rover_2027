"""Joystick driving: joy in, velocity commands, the mode and e-stop requests out.

Hold the dead man button to drive. The sticks are shaped by a deadband and expo, and the command is
limited in how fast it may change. The e-stop button stops and releases, the mode button steps
through the modes, and two buttons or one axis set the speed scale. Every axis and button number is
a parameter (config/devices/xbox.yaml), -1 disables it.

With the dead man let go, or joy lost, the command brakes to zero, a few zeros are sent and the
node goes quiet. While the e-stop is on it sends zero all the time.
"""

from geometry_msgs.msg import Twist
from rover_node_kit.node.parameters import NodeParameters
from rover_node_kit.node.runner import NodeProcess
from sensor_msgs.msg import Joy

from rover_teleop.input.device_map import DeviceMap
from rover_teleop.input.joy_frame import JoyFrame
from rover_teleop.input.stale_input import StaleInput
from rover_teleop.mapping.operator_node import OperatorNode
from rover_teleop.shaping.axis_shaper import AxisShaper
from rover_teleop.shaping.dead_man import DeadMan
from rover_teleop.shaping.edge_detector import EdgeDetector
from rover_teleop.shaping.slew_limiter import SlewLimiter

AXES = {"vx": 1, "vy": 0, "wz": 3, "scale": -1}
BUTTONS = {"deadman": 4, "estop": 1, "mode": 0, "scale_up": 5, "scale_down": -1}
NUMBERS = {
    "accel": 1.0,
    "decel": 2.0,
    "stop_decel": 4.0,
    "yaw_accel": 2.0,
    "deadband": 0.08,
    "expo": 0.3,
    "joy_timeout": 0.5,
    "yaw_brake_factor": 2.0,
}


class JoyMapperNode(OperatorNode):
    """Turns sensor_msgs/Joy into the commands of a context, at update_rate.

    Example:
        ros2 run rover_teleop teleop_joy --ros-args --params-file <share>/config/devices/xbox.yaml
    """

    def __init__(self, context=None):
        super().__init__("teleop_joy", speed_scale=0.5, context=context)
        p = self._declare_joy()
        self.settings = p
        self.device = DeviceMap(
            {k: p[f"axis_{k}"] for k in AXES},
            {k: p[f"invert_{k}"] for k in AXES},
            {k: p[f"button_{k}"] for k in BUTTONS},
        )
        self.shaper = AxisShaper(p["deadband"], p["expo"])
        self.dead_man = DeadMan(p["require_deadman"])
        self.edges = EdgeDetector()
        self.joy = StaleInput(p["joy_timeout"])
        self.limiters = [
            SlewLimiter(p["accel"], p["decel"]),
            SlewLimiter(p["accel"], p["decel"]),
            SlewLimiter(p["yaw_accel"], p["yaw_brake_factor"] * p["yaw_accel"]),
        ]
        self.targets = (0.0, 0.0, 0.0)
        self.enabled = False
        self.create_subscription(Joy, p["joy_topic"], self.on_joy, 10)
        self.create_timer(self.dt, self.tick)
        self.announce_mode()

    def _declare_joy(self):
        defaults = {f"axis_{k}": v for k, v in AXES.items()}
        defaults.update({f"invert_{k}": False for k in AXES})
        defaults.update({f"button_{k}": v for k, v in BUTTONS.items()})
        defaults.update(NUMBERS)
        defaults.update({"require_deadman": True, "joy_topic": "joy"})
        defaults["modes"] = list(self.profile.modes)
        defaults["initial_mode"] = self.profile.modes[0]
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        NodeParameters.guard(self, list(NUMBERS), positive=("joy_timeout",), fixed=tuple(defaults))
        p = {name: self.get_parameter(name).value for name in defaults}
        if p["deadband"] >= 1.0 or p["expo"] > 1.0:
            raise ValueError("parameter deadband must be below 1 and expo at most 1")
        self.modes = list(p["modes"])
        self.mode = p["initial_mode"]
        if self.mode not in self.modes or not set(self.modes) <= set(self.profile.modes):
            raise ValueError(f"parameters modes and initial_mode: {self.modes}, {self.mode}")
        return p

    def on_joy(self, msg):
        """Act on the buttons that were pressed and keep the stick targets."""
        frame = JoyFrame.of(msg)

        def pressed(key):
            return self.edges.pressed(self.device, frame, key)

        # A button already down in the first message may stop the rover, but never releases it.
        if pressed("estop") and (not self.edges.first or not self.estop):
            self.toggle_estop()
        if pressed("mode"):
            i = self.modes.index(self.mode)
            self.set_mode(self.modes[(i + 1) % len(self.modes)])
        if pressed("scale_up"):
            self.change_scale(1)
        if pressed("scale_down"):
            self.change_scale(-1)
        if self.device.has_axis(frame, "scale"):
            self.speed.from_axis(self.device.axis(frame, "scale"))
        self.targets = tuple(
            self.shaper.shape(self.device.axis(frame, k)) for k in ("vx", "vy", "wz")
        )
        self.enabled = self.dead_man.allows(self.device, frame.buttons)
        self.edges.take(frame)
        self.joy.heard(self.get_clock().now())

    def _reset_limiters(self):
        for limiter in self.limiters:
            limiter.reset()

    def set_mode(self, name):
        self._reset_limiters()
        super().set_mode(name)

    def estop_changed(self):
        self._reset_limiters()
        self.get_logger().warn("E-STOP ON" if self.estop else "e-stop released")

    def tick(self):
        """Send one command from the latest targets."""
        if self.estop:
            self.send(Twist())
            return
        driving = self.joy.fresh(self.get_clock().now()) and self.enabled
        targets = self.targets if driving else (0.0, 0.0, 0.0)
        # dead man let go or joy lost: stop harder than easing the stick back
        brake = None if driving else self.settings["stop_decel"]
        gains = self.gains()
        x, y, z = (target * self.full(gain) for target, gain in zip(targets, gains, strict=False))
        twist = Twist()
        twist.linear.x = self.limiters[0].step(x, self.dt, brake)
        twist.linear.y = self.limiters[1].step(y, self.dt, brake)
        # a jog rate is not ramped, the angle it integrates into is already smooth
        twist.angular.z = z if gains[2].jog else self.limiters[2].step(z, self.dt)
        self.send(twist, engaged=driving)


def main():
    NodeProcess.run(JoyMapperNode, on_exit=lambda node: node.send_stop())


if __name__ == "__main__":
    main()
