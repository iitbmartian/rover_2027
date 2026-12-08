"""Keyboard driving for the rover, with the same keys as the Unity build.

    W / S               forward / reverse
    A / D               left / right, meaning depends on the mode
    C                   explicit only: sweep the wheels back to straight
    Space               stop driving; the wheels stay pointed where they are
    Shift               boost, hold shift with a letter key
    1 / 2 / 3 / 4       Ackermann / crab / spot / explicit
    X                   e-stop; press again to release
    + / -               speed scale
    Q or Ctrl-C         quit

What A and D do in each mode:

    Ackermann  yaw rate, so the rover follows an arc. Front and rear counter-steer.
    Crab       sideways speed, so the rover slides without changing heading.
    Spot       spin rate. W and S do nothing here.
    Explicit   steering rate: slowly turns all four wheels together, like aiming the
               wheels of a shopping cart. Let go and they hold that angle. W and S then
               drive forward/reverse along wherever the wheels are currently pointed,
               and C sweeps them back to straight. Boost speeds up W/S only, not the
               A/D aiming rate, which is deliberately slow and un-boostable.
               The live angle is shown on screen and read back from mobility/steer_aim.
               Expect to overshoot the angle you wanted by roughly hold_time times the
               sweep rate, about six degrees at the defaults, because a terminal key
               lapses rather than releasing. Trim it with a tap of the opposite key.

Publishes geometry_msgs/TwistStamped on cmd_vel and std_msgs/String on mobility/steer_mode, and
subscribes to std_msgs/Float64 on mobility/steer_aim to show and recentre the explicit
angle. In explicit mode angular.z carries a steering rate rather than a
body yaw rate, which swerve_kinematics integrates, which is why the angle survives
a key release. Terminal keyboards send no key-release event, so a key is held for
hold_time seconds after the last repeat and then lapses -- and, since most terminals
only auto-repeat one held key at a time, holding two keys together (e.g. W+A for an
arc) can drop one of them early. window.py (teleop_rover_gui) reads real per-key press/release
events instead and does not have either limitation; use it if that shows up for you.
Both share the exact same driving logic (core.TeleopCore), so the two never
disagree about what a key does.
"""

import math
import os
import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist
from rover_node_kit.node.runner import NodeProcess
from std_msgs.msg import String

from rover_drive_control.core import MODE_KEYS, SCALE_KEYS, TeleopCore

HELP = __doc__.split("Publishes")[0]


class EscapeFilter:
    """Drops escape sequences, such as the arrow keys' ESC [ A, so their letters are not keys."""

    def __init__(self):
        self.state = 0  # 0 plain, 1 after ESC, 2 inside a sequence

    def feed(self, ch):
        """The key to press for this character, or None."""
        if self.state == 0:
            if ch == "\x1b":
                self.state = 1
                return None
            return ch
        if self.state == 1:
            if ch in "[O":
                self.state = 2
                return None
            self.state = 0
            return self.feed(ch)  # a lone ESC, the next key is a key
        if "@" <= ch <= "~":  # the final byte ends the sequence
            self.state = 0
        return None


class Teleop(TeleopCore):
    def __init__(self):
        super().__init__("teleop_rover")
        self.held = {}
        self.shown = None  # last aim printed, in whole degrees
        self.create_timer(self.dt, self.step)

    def press(self, ch):
        now = self.get_clock().now().nanoseconds * 1e-9
        boost = ch.isupper()
        low = ch.lower()

        if low in MODE_KEYS:
            # Drop any held key rather than let it be reinterpreted under the new
            # mode's semantics for up to hold_time: a body-yaw rate is not a steering
            # rate, and vice versa.
            self.held.clear()
            self.set_mode(MODE_KEYS[low])
            self.shown = None  # force the aim readout to redraw
            print(f"\r  mode: {self.mode}          ")
            return
        if low == " ":
            # Stop means stop driving. It also calls off a sweep in progress, since a
            # sweep is something moving, but it leaves the wheels pointed where they are.
            self.held.clear()
            self.stop()
            return
        if low == "c":
            self.recentre_on()
            return
        if low == "x":
            self.toggle_estop()
            return
        if ch in SCALE_KEYS:
            self.change_scale(SCALE_KEYS[ch])
            print(f"\r  speed x{self.scale:.1f}          ")
            return
        if low in "wasd":
            if low in "ad":
                self.recentre = False  # aiming by hand overrides the sweep home
            self.held[low] = (now, boost)

    def estop_changed(self):
        self.held.clear()
        self.shown = None
        state = "E-STOP ON, X releases" if self.estop else "e-stop released"
        print(f"\r  {state}          ")

    def step(self):
        p = self.get_parameter
        now = self.get_clock().now().nanoseconds * 1e-9
        hold = p("hold_time").value
        self.held = {k: v for k, v in self.held.items() if now - v[0] < hold}

        if self.mode == "explicit":
            # Shift is a drive boost only here, so it is taken from the W/S keys alone
            # rather than from any held key. The sweep rate is deliberately fixed.
            boost_active = any(b for k, (_, b) in self.held.items() if k in "ws")
        else:
            boost_active = any(b for _, b in self.held.values())

        fwd = (1.0 if "w" in self.held else 0.0) - (1.0 if "s" in self.held else 0.0)
        turn = (1.0 if "a" in self.held else 0.0) - (1.0 if "d" in self.held else 0.0)

        self.drive(fwd, turn, boost_active)
        if self.mode == "explicit":
            self.report_aim()

    def report_aim(self):
        """Show the live steering angle, redrawn only when the whole degree changes.

        sys.stdout.write rather than print: the terminal is in raw mode, where a newline
        moves down without returning to column zero.
        """
        deg = round(math.degrees(self.aim))
        if deg != self.shown:
            self.shown = deg
            sys.stdout.write(f"\r  aim: {deg:+4d} deg   ")
            sys.stdout.flush()


def main():
    stop = NodeProcess.init_with_stop_event()
    node = Teleop()
    print(HELP)
    node.mode_pub.publish(String(data="ackermann"))

    fd = sys.stdin.fileno()
    interactive = os.isatty(fd)
    old = termios.tcgetattr(fd) if interactive else None
    keys = EscapeFilter()
    try:
        if interactive:
            tty.setraw(fd)
        while rclpy.ok() and not stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.01)
            if interactive and select.select([sys.stdin], [], [], 0.0)[0]:
                ch = keys.feed(sys.stdin.read(1))
                if ch is None:
                    continue
                if ch in ("\x03", "q", "Q"):
                    break
                node.press(ch)
    finally:
        if interactive:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
        node.send(Twist())
        rclpy.spin_once(node, timeout_sec=0.1)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
