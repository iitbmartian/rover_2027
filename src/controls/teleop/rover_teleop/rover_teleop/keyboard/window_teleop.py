"""Keyboard driving for the rover, windowed version.

Same keys and modes as terminal_teleop.py -- see its docstring for the full mode
explanation. W/S forward-reverse, A/D left-right (meaning depends on mode), C sweep
to straight (explicit only), Space stop, Shift boost, 1/2/3/4 pick the
mode, +/- change the speed scale, X or the button stops (e-stop) and releases, Q or Escape quit.

The only real difference from terminal_teleop.py is how keys are read: this window gets
real, independent press and release events per key from the OS (X11/Wayland), rather
than raw terminal bytes. A raw terminal only reliably auto-repeats one held key at a
time and never sends a release event at all, so holding two keys together (e.g. W+A
to drive an arc) can silently drop one of them. This window doesn't have that
problem -- W and A each stay genuinely held for exactly as long as each is
physically down.

Click into this window once to give it keyboard focus (it tries to take focus on
its own when it opens, but some window managers require the click anyway), then
drive. Publishes geometry_msgs/TwistStamped on cmd_vel_teleop and std_msgs/String on
mobility/steer_mode, and subscribes to std_msgs/Float64 on mobility/steer_aim -- the same
topics terminal_teleop.py uses, and the exact same driving logic
(KeyboardNode), so the two are interchangeable from anywhere else's
point of view; run either, or both.
"""

import math
import tkinter as tk

import rclpy
from rover_node_kit.node.runner import NodeProcess

from rover_teleop.keyboard.key_state import DRIVE_KEYS, KeyState
from rover_teleop.keyboard.keyboard_node import SCALE_KEYS, KeyboardNode
from rover_teleop.keyboard.window_view import WindowView

# Generous on purpose: on a loaded machine Tk's timers and the key events they race are both late.
# Tune key_release_debounce_ms in config/devices/keyboard.yaml.
DEFAULT_RELEASE_DEBOUNCE_MS = 250


class WindowTeleop(KeyboardNode):
    """Reads real press and release events of a Tk window and drives from them.

    Example:
        ros2 run rover_teleop teleop_rover_gui
    """

    def __init__(self):
        self.view = None  # the stop may be heard before the window exists
        super().__init__("teleop_rover_gui")
        self.stop_requested = None  # set by main, from SIGINT and SIGTERM
        self.declare_parameter("key_release_debounce_ms", DEFAULT_RELEASE_DEBOUNCE_MS)
        self._quitting = False
        self._tick_id = None

        self.root = tk.Tk()
        self.root.title("Rover teleop")
        self.root.geometry("420x370")
        self.root.resizable(False, False)
        self.root.protocol("WM_DELETE_WINDOW", self._quit)
        self.keys = KeyState(
            self.root.after,
            self.root.after_cancel,
            lambda: self.get_parameter("key_release_debounce_ms").value,
        )
        self.view = WindowView(self.root, self.toggle_estop)
        self.view.show_estop(self.estop)

        self.root.bind("<KeyPress>", self._on_press)
        self.root.bind("<KeyRelease>", self._on_release)
        self.root.bind("<FocusOut>", self._on_focus_out)
        self.root.bind("<FocusIn>", self._on_focus_in)
        self.root.focus_force()

        self._tick_ms = max(1, int(self.dt * 1000))
        self._tick_id = self.root.after(self._tick_ms, self._tick)

    def estop_changed(self):
        if self.view is None:
            return
        if self.estop:
            self.keys.clear_drive_keys()
        self.view.show_estop(self.estop)

    def _refresh_ui(self):
        stopped = "   E-STOP" if self.estop else ""
        status = f"{self.mode.title()}   x{self.scale:.1f}{stopped}"
        aim = f"aim: {math.degrees(self.aim):+4.0f} deg" if self.jogging else ""
        self.view.show(status, self.keys.down, aim)

    def _on_press(self, event):
        sym = event.keysym
        low = sym.lower()
        if low in ("shift_l", "shift_r"):
            self.keys.press("shift")
            return
        if low in DRIVE_KEYS:
            if low in ("a", "d"):
                self.recentre = False  # aiming by hand overrides the sweep home
            self.keys.press(low)
            return
        mode = self.mode_of_key(sym)
        if mode:
            self.keys.clear_drive_keys()
            self.set_mode(mode)
            return
        if low == "c":
            self.recentre_on()
            return
        if low == "x":
            self.toggle_estop()
            return
        char = {"kp_add": "+", "kp_subtract": "-"}.get(low, event.char)
        if char in SCALE_KEYS:
            self.change_scale(SCALE_KEYS[char])
            return
        if low == "space":
            self.keys.clear_drive_keys()
            self.stop()
            return
        if low in ("q", "escape"):
            self._quit()

    def _on_release(self, event):
        low = event.keysym.lower()
        if low in ("shift_l", "shift_r"):
            self.keys.release("shift")
        elif low in DRIVE_KEYS:
            self.keys.release(low)

    def _on_focus_out(self, event):
        # Only the window itself losing focus: Tk also reports focus moving between child widgets.
        # A key let go while another window has focus would otherwise stay held.
        if event.widget is self.root:
            self.keys.clear_all()
            self.view.show_focus(False)

    def _on_focus_in(self, event):
        if event.widget is self.root:
            self.view.show_focus(True)

    def _tick(self):
        # One non blocking spin only: every extra spin is time the single threaded Tk loop cannot
        # spend on a key event, and a late one looks like a dropped key.
        if self.stop_requested is not None and self.stop_requested.is_set():
            self._quit()
            return
        rclpy.spin_once(self, timeout_sec=0)

        down = self.keys.down
        fwd = (1.0 if down["w"] else 0.0) - (1.0 if down["s"] else 0.0)
        turn = (1.0 if down["a"] else 0.0) - (1.0 if down["d"] else 0.0)
        self.drive(fwd, turn, down["shift"])
        self._refresh_ui()

        self._tick_id = self.root.after(self._tick_ms, self._tick)

    def _quit(self):
        if self._quitting:
            return
        self._quitting = True
        if self._tick_id is not None:
            self.root.after_cancel(self._tick_id)
            self._tick_id = None
        self.send_stop()
        rclpy.spin_once(self, timeout_sec=0.1)
        self.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        try:
            self.root.destroy()
        except tk.TclError:
            pass


def main():
    stop = NodeProcess.init_with_stop_event()
    node = WindowTeleop()
    node.stop_requested = stop
    node.announce_mode()
    try:
        node.root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        node._quit()


if __name__ == "__main__":
    main()
