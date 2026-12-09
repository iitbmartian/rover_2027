"""Keyboard driving for the rover, windowed version.

Same keys and modes as terminal_teleop.py -- see its docstring for the full mode
explanation. W/S forward-reverse, A/D left-right (meaning depends on mode), C sweep
to straight (explicit only), Space stop, Shift boost, 1/2/3/4 pick the
mode, +/- change the speed scale, M switches between driving and the arm, X or the button
stops (e-stop) and releases, Q or Escape quit. In the arm context each joint has a pair of keys,
shown in the window and set in config/devices/keyboard.yaml.

The only real difference from terminal_teleop.py is how keys are read: this window gets
real, independent press and release events per key from the OS (X11/Wayland), rather
than raw terminal bytes. A raw terminal only reliably auto-repeats one held key at a
time and never sends a release event at all, so holding two keys together (e.g. W+A
to drive an arc) can silently drop one of them. This window doesn't have that
problem -- W and A each stay genuinely held for exactly as long as each is
physically down.

Click into this window once to give it keyboard focus (it tries to take focus on
its own when it opens, but some window managers require the click anyway), then
drive. It publishes the same topics as terminal_teleop.py, with the exact same command
logic (KeyboardNode), so the two are interchangeable from anywhere else's
point of view; run either, or both.
"""

import math
import tkinter as tk

import rclpy
from rover_node_kit.node.parameters import NodeParameters
from rover_node_kit.node.runner import NodeProcess

from rover_teleop.keyboard.key_state import DRIVE_KEYS, KeyState
from rover_teleop.keyboard.keyboard_node import SCALE_KEYS, KeyboardNode
from rover_teleop.keyboard.window_view import WindowView

SHIFT_KEYS = ("shift_l", "shift_r")
KEYPAD_SCALE = {"kp_add": "+", "kp_subtract": "-"}


class WindowTeleop(KeyboardNode):
    """Reads real press and release events of a Tk window and drives from them.

    Example:
        ros2 run rover_teleop teleop_rover_gui --ros-args --params-file <share>/config/names.yaml
    """

    def __init__(self, **node_kwargs):
        self.view = None  # the stop may be heard before the window exists
        self.keys = None
        super().__init__("teleop_rover_gui", **node_kwargs)
        self.stop_requested = None  # set by main, from SIGINT and SIGTERM
        # ms a KeyRelease is pending, so that an autorepeat KeyPress cancels it
        self.read_setting("key_release_debounce_ms")
        NodeParameters.guard(
            self, ["key_release_debounce_ms"], positive=("key_release_debounce_ms",)
        )
        self._actions = {"c": self.recentre_on, "x": self.toggle_estop, "m": self.toggle_context}
        self._quitting = False
        self._tick_id = None

        self.root = tk.Tk()
        self.root.title("Rover teleop")
        self.root.geometry("420x440")
        self.root.resizable(False, False)
        self.root.protocol("WM_DELETE_WINDOW", self._quit)
        self.keys = KeyState(
            self.root.after,
            self.root.after_cancel,
            lambda: self.get_parameter("key_release_debounce_ms").value,
            (*DRIVE_KEYS, *self.arm_keys.keys),
        )
        self.view = WindowView(self.root, self.toggle_estop, self.arm_keys.legend())
        self.view.show_estop(self.estop, self.stop_unsent)

        self.root.bind("<KeyPress>", self._on_press)
        self.root.bind("<KeyRelease>", self._on_release)
        self.root.bind("<FocusOut>", self._on_focus_out)
        self.root.bind("<FocusIn>", self._on_focus_in)
        self.root.focus_force()

        self._tick_ms = max(1, int(self.dt * 1000))
        self._tick_id = self.root.after(self._tick_ms, self._tick)

    def drop_keys(self):
        """The held keys count as let go, and stay ignored until they are really released."""
        if self.keys is not None:
            self.keys.clear_motion_keys()

    def estop_changed(self):
        if self.view is None:
            return
        if self.estop or self.stop_unsent:
            self.drop_keys()
        self.view.show_estop(self.estop, self.stop_unsent)

    def _refresh_ui(self):
        stopped = "   STOP NOT SENT" if self.stop_unsent else "   E-STOP" if self.estop else ""
        if self.active_context == self.arm_profile.name:
            status = f"Arm   x{self.scale:.1f}{stopped}"
            moving = self.arm_keys.moving({k for k, down in self.keys.down.items() if down})
            detail = ", ".join(moving)
        else:
            mode = (self.mode or "no mode yet").title()
            status = f"Drive   {mode}   x{self.scale:.1f}{stopped}"
            detail = f"aim: {math.degrees(self.aim):+4.0f} deg" if self.jogging else ""
        self.view.show(status, self.keys.down, detail)

    def _on_press(self, event):
        sym = event.keysym
        low = sym.lower()
        char = KEYPAD_SCALE.get(low, event.char)
        if low in SHIFT_KEYS:
            self.keys.press("shift")
        elif low in self.keys.down:
            if low in ("a", "d"):
                self.recentre = False  # aiming by hand overrides the sweep home
            self.keys.press(low)
        elif self.mode_of_key(sym):
            self.drop_keys()
            self.request_mode(self.mode_of_key(sym))
        elif low in self._actions:
            self._actions[low]()
        elif char in SCALE_KEYS:
            self.change_scale(SCALE_KEYS[char])
        elif low == "space":
            self.drop_keys()
            self.stop()
        elif low in ("q", "escape"):
            self._quit()

    def _on_release(self, event):
        low = event.keysym.lower()
        if low in SHIFT_KEYS:
            self.keys.release("shift")
        elif low in self.keys.down:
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
        self.command({key for key, held in down.items() if held}, down["shift"])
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
    try:
        node.root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        node._quit()


if __name__ == "__main__":
    main()
