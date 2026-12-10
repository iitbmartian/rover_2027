"""Keyboard driving for the rover, with the same keys as the Unity build.

    W / S               forward / reverse
    A / D               left / right, meaning depends on the mode
    C                   explicit only: sweep the wheels back to straight
    Space               stop driving; the wheels stay pointed where they are
    Shift               boost, hold shift with a letter key
    1 / 2 / 3 / 4       Ackermann / crab / spot / explicit
    X                   e-stop; press again to release
    + / -               drive speed scale
    M                   switch between driving and the arm
    Q or Ctrl-C         quit

In the arm context each arm axis has a pair of keys (plus, minus), set in
config/devices/keyboard.yaml and listed when the node starts. The arm gets only that intent on
arm/jog; its speeds are set in configs/arm/limits.yaml, so + and - do nothing there.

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

With no key held a few zeros are sent and the node goes quiet.

Driving publishes geometry_msgs/TwistStamped on cmd_vel_teleop, asks for a mode through the
service mobility/set_steer_mode (the modes are those mobility lists on mobility/steer_modes), and
subscribes to std_msgs/Float64 on mobility/steer_aim to show and recentre the explicit angle.
In explicit mode the steering rate goes on mobility/steer_rate_cmd
(std_msgs/Float64), which swerve_kinematics integrates, which is why the angle survives a key
release. The arm keys publish rover_msgs/ArmJog on arm/jog. Every name is in
config/names.yaml. Terminal keyboards send no key-release event, so a key is held for hold_time
seconds after the last repeat and then lapses, and, since most terminals only auto-repeat one
held key at a time, holding two keys together (e.g. W+A for an arc) can drop one of them early.
window_teleop.py (teleop_rover_gui) reads real per-key press/release events instead and does not
have either limitation; use it if that shows up for you.
Both share the exact same driving logic (KeyboardNode), so the two never
disagree about what a key does.
"""

import math
import os
import select
import sys
import termios
import tty

import rclpy
from rover_node_kit.node.parameters import NodeParameters
from rover_node_kit.node.runner import NodeProcess

from rover_teleop.keyboard.escape_filter import EscapeFilter
from rover_teleop.keyboard.keyboard_node import SCALE_KEYS, KeyboardNode

HELP = __doc__.split("With no key")[0]


class TerminalTeleop(KeyboardNode):
    """Reads raw terminal keys; a key lapses hold_time after its last repeat.

    Example:
        ros2 run rover_teleop teleop_rover --ros-args --params-file <share>/config/names.yaml ...
    """

    def __init__(self, **node_kwargs):
        super().__init__("teleop_rover", **node_kwargs)
        self.hold_time = self.read_setting("hold_time")  # s a key stays live after its last repeat
        NodeParameters.guard(self, ["hold_time"], positive=("hold_time",))
        self.held = {}  # key -> (time of the last repeat, shift held)
        self.shown = None  # last aim printed, in whole degrees
        self._keys = {" ": self._stop, "c": self.recentre_on, "x": self.toggle_estop}
        self._keys["m"] = self.toggle_context
        self.wall_timer(self.dt, self.step)

    def press(self, ch):
        """Act on one typed key."""
        low = ch.lower()
        mode = self.mode_of_key(low)
        if mode:
            self.drop_keys()  # a held key under the old mode would mean something else
            self.request_mode(mode)
            print(f"\r  asked for mode: {mode}          ")
        elif low in self._keys:
            self._keys[low]()
        elif ch in SCALE_KEYS:
            self.change_scale(SCALE_KEYS[ch])
            print(f"\r  speed x{self.scale:.1f}          ")
        elif low in "wasd" or low in self.arm_keys.keys:
            if low in "ad":
                self.recentre = False  # aiming by hand overrides the sweep home
            self.held[low] = (self.wall_time(), ch.isupper())

    def _stop(self):
        # Stop means stop driving. It also calls off a sweep in progress, since a sweep is
        # something moving, but it leaves the wheels pointed where they are.
        self.drop_keys()
        self.stop()

    def drop_keys(self):
        """The held keys count as let go, and the aim readout is drawn again."""
        self.held.clear()
        self.shown = None

    def context_changed(self):
        """Announce the context on the screen, and let go of the keys."""
        super().context_changed()
        print(f"\r  control: {self.active_context}          ")

    def estop_changed(self):
        self.drop_keys()
        if self.stop_unsent:
            state = "STOP NOT SENT, sending again"
        else:
            state = "E-STOP ON, X releases" if self.estop else "e-stop released"
        print(f"\r  {state}          ")

    def step(self):
        """One tick: the keys that have not lapsed become a command."""
        now = self.wall_time()
        self.held = {k: v for k, v in self.held.items() if now - v[0] < self.hold_time}
        # Shift is a drive boost only in a jog mode, so it is taken from the W/S keys alone
        # rather than from any held key. The sweep rate is deliberately fixed.
        boosting = [
            boost for key, (_, boost) in self.held.items() if not self.jogging or key in "ws"
        ]
        self.command(set(self.held), any(boosting))
        if self.jogging and self.active_context == self.profile.name:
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


class RawTerminal:
    """Standard input in raw mode while in use, read one key at a time.

    It reads the file descriptor itself: Python's buffered stdin takes the bytes of an arrow key
    in one go, and the rest of the sequence then waits for the next key.

    Example:
        with RawTerminal(sys.stdin.fileno()) as terminal:
            key = terminal.key()  # "w", or None while nothing was typed
    """

    def __init__(self, fd):
        self._fd = fd
        self._interactive = os.isatty(fd)
        self._old = None
        self._escapes = EscapeFilter()

    def __enter__(self):
        if self._interactive:
            self._old = termios.tcgetattr(self._fd)
            tty.setraw(self._fd)
        return self

    def __exit__(self, *error):
        if self._interactive:
            termios.tcsetattr(self._fd, termios.TCSADRAIN, self._old)

    def key(self):
        """The key typed, or None for no key, a part of an escape sequence or a lone byte."""
        if not self._interactive or not select.select([self._fd], [], [], 0.0)[0]:
            return None
        return self._escapes.feed(os.read(self._fd, 1).decode("utf-8", "ignore")) or None


def read_keys(node, terminal, stop):
    """Spin the node and hand it the keys typed, until a stop signal, q or Ctrl-C."""
    while rclpy.ok() and not stop.is_set():
        rclpy.spin_once(node, timeout_sec=0.01)
        ch = terminal.key()
        if ch in ("\x03", "q", "Q"):
            return
        if ch:
            node.press(ch)


def main():
    stop = NodeProcess.init_with_stop_event()
    node = TerminalTeleop()
    print(HELP)
    print(f"  arm keys: {node.arm_keys.legend()}")
    try:
        with RawTerminal(sys.stdin.fileno()) as terminal:
            read_keys(node, terminal, stop)
    finally:
        node.send_stop()
        rclpy.spin_once(node, timeout_sec=0.1)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
