"""Joystick driving: joy in, cmd_vel, the steering mode and e-stop requests out.

Hold the dead man button to drive. The sticks are shaped by a deadband and expo, and the command is
limited in how fast it may change. The e-stop button stops and releases, the mode button steps
through the modes, and two buttons or one axis set the speed scale. Every axis and button number is
a parameter (config/teleop.yaml), -1 disables it.
"""

import math

from geometry_msgs.msg import Twist
from rover_drive_kinematics.angles.ramp import Ramp
from rover_node_kit.node.parameters import NodeParameters
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.safety.freshness import Freshness
from sensor_msgs.msg import Joy
from std_msgs.msg import String

from rover_drive_control.core import MIN_SCALE, MODE_KEYS, TeleopCore

AXES = {"vx": 1, "vy": 0, "wz": 3, "scale": -1}
BUTTONS = {"deadman": 4, "estop": 1, "mode": 0, "scale_up": 5, "scale_down": -1}


class SlewLimiter:
    """Limits how fast a value changes. Braking has its own rate. A rate of 0 means no limit."""

    def __init__(self, rate, decel_rate):
        self.rate, self.decel_rate = rate, decel_rate
        self.value = 0.0

    def reset(self):
        self.value = 0.0

    def step(self, target, dt, brake_rate=None):
        """brake_rate, when given, replaces the braking rate for this step."""
        if not math.isfinite(target):
            target = 0.0
        braking = abs(target) < abs(self.value) or target * self.value < 0.0
        rate = (self.decel_rate if brake_rate is None else brake_rate) if braking else self.rate
        self.value = target if rate <= 0.0 else Ramp.toward(self.value, target, rate * dt)
        return self.value


def shape(x, deadband, expo):
    """Deadband with rescale, then expo. A value that is not finite is zero."""
    if not math.isfinite(x) or abs(x) < deadband:
        return 0.0
    x = math.copysign((min(1.0, abs(x)) - deadband) / (1.0 - deadband), x)
    return (1.0 - expo) * x + expo * x**3


class TeleopJoy(TeleopCore):
    def __init__(self):
        super().__init__("teleop_joy", speed_scale=0.5)
        defaults = {f"axis_{k}": v for k, v in AXES.items()}
        defaults.update({f"invert_{k}": False for k in AXES})
        defaults.update({f"button_{k}": v for k, v in BUTTONS.items()})
        numbers = {
            "accel": 1.0,
            "decel": 2.0,
            "stop_decel": 4.0,
            "yaw_accel": 2.0,
            "deadband": 0.08,
        }
        numbers.update({"expo": 0.3, "joy_timeout": 0.5, "yaw_brake_factor": 2.0})
        defaults.update(numbers)
        defaults.update({"require_deadman": True, "initial_mode": "ackermann"})
        defaults["modes"] = ["ackermann", "crab", "spot", "explicit"]
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        NodeParameters.guard(self, list(numbers), positive=("joy_timeout",), fixed=tuple(defaults))
        p = {name: self.get_parameter(name).value for name in defaults}
        if p["deadband"] >= 1.0 or p["expo"] > 1.0:
            raise ValueError("parameter deadband must be below 1 and expo at most 1")
        self.modes = list(p["modes"])
        self.mode = p["initial_mode"]
        if self.mode not in self.modes or not set(self.modes) <= set(MODE_KEYS.values()):
            raise ValueError(f"parameters modes and initial_mode: {self.modes}, {self.mode}")
        self.settings = p
        self.limiters = [
            SlewLimiter(p["accel"], p["decel"]),
            SlewLimiter(p["accel"], p["decel"]),
            SlewLimiter(p["yaw_accel"], p["yaw_brake_factor"] * p["yaw_accel"]),
        ]
        self.targets = (0.0, 0.0, 0.0)
        self.enabled = False
        self.last_joy = None
        self.last_buttons = None
        self.create_subscription(Joy, "joy", self.on_joy, 10)
        self.create_timer(self.dt, self.tick)
        self.mode_pub.publish(String(data=self.mode))

    def _axis(self, msg, key):
        i = self.settings[f"axis_{key}"]
        if not 0 <= i < len(msg.axes) or not math.isfinite(msg.axes[i]):
            return 0.0
        value = max(-1.0, min(1.0, msg.axes[i]))
        return -value if self.settings[f"invert_{key}"] else value

    def _held(self, buttons, key):
        i = self.settings[f"button_{key}"]
        return 0 <= i < len(buttons) and buttons[i] == 1

    def _pressed(self, msg, key):
        return self._held(msg.buttons, key) and not self._held(self.last_buttons or [], key)

    def on_joy(self, msg):
        # A button already down in the first message may stop the rover, but never releases it.
        if self._pressed(msg, "estop") and (self.last_buttons is not None or not self.estop):
            self.toggle_estop()
        if self._pressed(msg, "mode"):
            i = self.modes.index(self.mode)
            self.set_mode(self.modes[(i + 1) % len(self.modes)])
        if self._pressed(msg, "scale_up"):
            self.change_scale(1)
        if self._pressed(msg, "scale_down"):
            self.change_scale(-1)
        i = self.settings["axis_scale"]
        if 0 <= i < len(msg.axes) and math.isfinite(msg.axes[i]):
            self.scale = MIN_SCALE + (1.0 - MIN_SCALE) * (self._axis(msg, "scale") + 1.0) / 2.0
        deadband, expo = self.settings["deadband"], self.settings["expo"]
        self.targets = tuple(shape(self._axis(msg, k), deadband, expo) for k in ("vx", "vy", "wz"))
        self.enabled = self._held(msg.buttons, "deadman") or not self.settings["require_deadman"]
        self.last_buttons = list(msg.buttons)
        self.last_joy = self.get_clock().now()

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
        if self.estop:
            self.send(Twist())
            return
        p = self.get_parameter
        live = Freshness.fresh(self.get_clock().now(), self.last_joy, self.settings["joy_timeout"])
        driving = live and self.enabled
        vx, vy, wz = self.targets if driving else (0.0, 0.0, 0.0)
        # dead man let go or joy lost: stop harder than easing the stick back
        brake = None if driving else self.settings["stop_decel"]
        speed = p("max_speed").value * self.scale
        t = Twist()
        t.linear.x = self.limiters[0].step(
            0.0 if self.mode == "spot" else vx * speed, self.dt, brake
        )
        t.linear.y = self.limiters[1].step(
            vy * speed if self.mode == "crab" else 0.0, self.dt, brake
        )
        if self.mode == "explicit":
            # a steering rate: not ramped, the angle it integrates into is already smooth
            t.angular.z = wz * p("max_steer_rate").value
        else:
            top = {"ackermann": p("max_yaw_rate").value * self.scale}
            top["spot"] = p("max_spin_rate").value * self.scale
            t.angular.z = self.limiters[2].step(wz * top.get(self.mode, 0.0), self.dt)
        self.send(t)


def main():
    NodeProcess.run(TeleopJoy, on_exit=lambda node: node.send(Twist()))


if __name__ == "__main__":
    main()
