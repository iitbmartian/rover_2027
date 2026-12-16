#!/usr/bin/env python3
"""Test the four wheels from one window: duty runs, angle and speed setpoints, every reading.

python3 tools/pi/bench_gui.py [--pi user@pi-address] [--max-duty 0.4] [--wheels br,fl]

Runs on the operator computer, in the Pi's ROS domain (export ROS_DOMAIN_ID=10), or on the Pi.
Duty mode needs `~/rover.sh start boards` on the Pi, angle and speed mode `~/rover.sh start loops`
(README.md here, section 7). --pi lets the Check sensors button ask the board for its AS5600, IMU
and I2C state over SSH, which ROS does not carry.

A duty run lasts its time and stops; with steering at most 5 s. A setpoint holds until Stop: a
stopped wheel gets no effort while others still have setpoints, and once the last one stops, the
loops hold the wheels still. STOP ALL, Space or Escape stops every wheel and, with setpoints,
engages the brake, which cuts the loops' effort. A lost link: the board stops its motors 200 ms
after the last motors frame, and the loops hold the wheels still 0.3 s after the last setpoint.
"""

import argparse
import math
import os
import sys
import time
import tkinter as tk
from pathlib import Path

import rclpy
from bench.bench_commands import DutyLimits, DutySchedule, SetpointBook, SetpointLimits
from bench.bench_link import BenchNode
from bench.command_signs import CommandSigns
from bench.pi_sensor_check import PiSensorCheck
from bench.wheel_book import WheelBook, WheelText
from bench.wheel_frames import SENSOR_CHECK_TYPE, WheelFrames
from rover_configs import ConfigLoader
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader
from rover_node_kit.values.rover_values import RoverValues

WHEELS = ("fl", "fr", "bl", "br")  # panel order: front row, then back row
REPO = Path(__file__).resolve().parents[2]
SEND_PERIOD = 0.02  # s, duties and setpoints at 50 Hz
TEXT_PERIOD = 0.2  # s between refreshes of the readings
MAX_DUTY_CAP = 0.9  # max_duty of configs/mobility/targets/real_drive.yaml
DUTY, LOOPS = "duty", "loops"
RED = "#b3141f"


class WheelPanel:
    """One wheel's readings and buttons."""

    def __init__(self, parent, wheel, window):
        self.wheel = wheel
        self.fields = {}  # entry name: tk.Entry
        self.frame = tk.LabelFrame(parent, text=f" {wheel} ", font=("", 12, "bold"))
        self.text = tk.Label(self.frame, justify="left", anchor="nw", font=("TkFixedFont", 10))
        self.text.pack(fill="x", padx=6, pady=4)
        self.duty_row = self._row(
            window,
            (("drive", "0.20"), ("steer", "0.20"), ("s", "2")),
            (("Drive", "drive"), ("Steer", "steer"), ("Both", "both")),
            window.start_duty,
        )
        self.loop_row = self._row(
            window,
            (("theta deg", "0"), ("omega rad/s", "0.0")),
            (("Send theta", "angle"), ("Send omega", "speed"), ("Send both", "both")),
            window.send_setpoint,
        )
        tools = tk.Frame(self.frame)
        tools.pack(fill="x", padx=6, pady=(0, 4))
        tk.Button(tools, text="Check sensors", command=lambda: window.check(wheel)).pack(
            side="left"
        )
        self.message = tk.Label(tools, fg=RED, anchor="w", wraplength=360, justify="left")
        self.message.pack(side="left", padx=6)

    def _row(self, window, entries, buttons, action):
        row = tk.Frame(self.frame)
        for col, (name, value) in enumerate(entries):
            tk.Label(row, text=name).grid(row=0, column=2 * col, sticky="e")
            entry = tk.Entry(row, width=6)
            entry.insert(0, value)
            entry.grid(row=0, column=2 * col + 1, padx=(2, 8))
            self.fields[name] = entry
        bar = tk.Frame(row)
        bar.grid(row=1, column=0, columnspan=2 * len(entries), sticky="w", pady=2)
        for text, what in buttons:
            tk.Button(bar, text=text, width=9, command=lambda w=what: action(self.wheel, w)).pack(
                side="left", padx=1
            )
        tk.Button(
            bar, text="Stop", width=6, bg=RED, fg="white", command=lambda: window.stop(self.wheel)
        ).pack(side="left", padx=(6, 0))
        return row

    def number(self, name):
        """The value of an entry; ValueError naming it when it is not a number."""
        text = self.fields[name].get().strip()
        try:
            return float(text)
        except ValueError:
            raise ValueError(f"{name}: '{text}' is not a number") from None

    def show_mode(self, mode):
        self.duty_row.pack_forget()
        self.loop_row.pack_forget()
        (self.duty_row if mode == DUTY else self.loop_row).pack(fill="x", padx=6, pady=2)

    def say(self, words):
        self.message.config(text=words)


class BenchWindow:
    """The whole window: brake bar, mode, and one panel per wheel."""

    def __init__(self, root, node, wheels, duty, setpoints, sensor_check):
        self.root, self.node, self.wheels = root, node, wheels
        self.duty, self.setpoints, self.sensor_check = duty, setpoints, sensor_check
        self.mode = tk.StringVar(value=DUTY)
        self.next_send = self.next_text = 0.0
        root.title("Wheel bench")
        root.protocol("WM_DELETE_WINDOW", self.close)
        for key in ("<space>", "<Escape>"):
            root.bind(key, lambda _e: self.stop_all())
        self._top_bar()
        grid = tk.Frame(root)
        grid.pack(fill="both", expand=True, padx=6, pady=6)
        self.panels = {}
        for i, wheel in enumerate(w for w in WHEELS if w in wheels):
            panel = WheelPanel(grid, wheel, self)
            panel.frame.grid(row=i // 2, column=i % 2, sticky="nsew", padx=4, pady=4)
            self.panels[wheel] = panel
        self.change_mode()

    def _top_bar(self):
        bar = tk.Frame(self.root)
        bar.pack(fill="x", padx=6, pady=(6, 0))
        tk.Button(
            bar,
            text="STOP ALL (Space)",
            bg=RED,
            fg="white",
            font=("", 12, "bold"),
            command=self.stop_all,
        ).pack(side="left")
        for text, mode in (("Duty", DUTY), ("Angle and speed", LOOPS)):
            tk.Radiobutton(
                bar, text=text, value=mode, variable=self.mode, command=self.change_mode
            ).pack(side="left", padx=6)
        tk.Button(bar, text="Release brake", command=lambda: self.node.request_brake(False)).pack(
            side="right"
        )
        tk.Button(bar, text="Engage brake", command=lambda: self.node.request_brake(True)).pack(
            side="right", padx=4
        )
        self.brake_text = tk.Label(bar, font=("", 11, "bold"))
        self.brake_text.pack(side="right", padx=8)
        self.banner = tk.Label(self.root, fg="white", bg=RED, font=("", 11, "bold"))
        self.banner.pack(fill="x", padx=6, pady=4)

    # -- commands ------------------------------------------------------------------------------
    def change_mode(self):
        self.stop_all()
        for panel in self.panels.values():
            panel.show_mode(self.mode.get())

    def start_duty(self, wheel, what):
        panel = self.panels[wheel]
        try:
            blocker = self.node.duty_blocker()
            if blocker:
                raise ValueError(blocker)
            if self.node.brake:
                raise ValueError("the brake is engaged")
            drive = panel.number("drive") if what in ("drive", "both") else 0.0
            steer = panel.number("steer") if what in ("steer", "both") else 0.0
            seconds = panel.number("s")
            self.duty.start(wheel, drive, steer, seconds, time.monotonic())
        except ValueError as problem:
            panel.say(str(problem))
            return
        panel.say("")

    def send_setpoint(self, wheel, what):
        panel = self.panels[wheel]
        try:
            blocker = self.node.setpoint_blocker()
            if blocker:
                raise ValueError(blocker)
            angle = math.radians(panel.number("theta deg")) if what != "speed" else None
            speed = panel.number("omega rad/s") if what != "angle" else None
            measured = self.node.book.angle(wheel, time.monotonic())
            self.setpoints.set(wheel, angle, speed, measured)
        except ValueError as problem:
            panel.say(str(problem))
            return
        panel.say("" if self.node.brake is False else "the brake is engaged: the loops hold")

    def stop(self, wheel):
        self.duty.stop(wheel)
        self.setpoints.clear(wheel)

    def stop_all(self):
        """Every wheel stops. In angle and speed mode the brake is engaged too: without setpoints
        the loops hold the wheels still (stale_brake), and only the brake cuts their effort."""
        self.duty.stop_all()
        had_setpoints = bool(self.setpoints.message()[0])
        self.setpoints.clear_all()
        if had_setpoints and self.node.brake is False:
            self.node.request_brake(True)

    def check(self, wheel):
        if self.sensor_check is None:
            self.panels[wheel].say("start the window with --pi user@pi-address to check sensors")
            return
        frames = self.node.frames[wheel]
        self.panels[wheel].say("asking the board through the Pi...")

        def answer(check, problem):
            self.root.after(0, lambda: self._checked(wheel, check, problem))

        self.sensor_check.start(frames.can_id(SENSOR_CHECK_TYPE), answer)

    def _checked(self, wheel, check, problem):
        self.node.book.take_check(wheel, check, time.monotonic(), problem)
        self.panels[wheel].say("")

    # -- loop ----------------------------------------------------------------------------------
    def tick(self):
        for _ in range(25):  # the waiting messages: about 800 a second come from four wheels
            rclpy.spin_once(self.node, timeout_sec=0.0)
        now = time.monotonic()
        if now >= self.next_send:
            self.next_send = now + SEND_PERIOD
            self._send(now)
        if now >= self.next_text:
            self.next_text = now + TEXT_PERIOD
            self._show(now)
        self.root.after(5, self.tick)

    def _send(self, now):
        if self.mode.get() == DUTY:
            if self.node.brake or self.node.duty_blocker():
                self.duty.stop_all()
            duties = self.duty.tick(now)
            if duties:
                self.node.send_duties(duties)
            return
        if self.setpoints.message()[0] and self.node.setpoint_blocker():
            self.setpoints.clear_all()
        names, position, velocity = self.setpoints.message()
        if names:
            self.node.send_setpoints(names, position, velocity)

    def _show(self, now):
        brake = {None: "brake: not heard", True: "BRAKE ENGAGED", False: "brake released"}
        answer = self.node.brake_answer
        self.brake_text.config(
            text=brake[self.node.brake] + (f"  ({answer})" if answer else ""),
            fg=RED if self.node.brake is not False else "#1b7a1b",
        )
        mode = self.mode.get()
        blocker = self.node.duty_blocker() if mode == DUTY else self.node.setpoint_blocker()
        self.banner.config(text=blocker, bg=RED if blocker else self.root.cget("bg"))
        for wheel, panel in self.panels.items():
            lines = WheelText.lines(self.node.book.view(wheel, now))
            lines.append(self._command_line(wheel, mode, now))
            panel.text.config(text="\n".join(lines))

    def _command_line(self, wheel, mode, now):
        if mode == DUTY:
            run = self.duty.run(wheel)
            if run is None:
                return "running   nothing"
            return (
                f"running   drive {run.drive:+.2f}  steer {run.steer:+.2f}"
                f"  {max(0.0, run.ends_at - now):.1f} s left"
            )
        point = self.setpoints.get(wheel)
        if point is None:
            return "setpoint  none (no effort)"
        angle = math.degrees(point.angle)
        return f"setpoint  theta {angle:+.1f} deg  omega {point.speed:+.2f} rad/s"

    def send_last_zeros(self):
        """Stop every wheel and send the zeros of the duty runs that were going."""
        self.stop_all()
        for _ in range(self.duty.limits.zero_frames):
            duties = self.duty.tick(time.monotonic())
            if duties:
                self.node.send_duties(duties)

    def close(self):
        self.send_last_zeros()
        self.root.destroy()


class BenchApp:
    """Reads the arguments and the rover's values, then runs the window."""

    @staticmethod
    def arguments(argv):
        parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
        parser.add_argument("--pi", default=os.environ.get("PI", ""), help="user@pi-address")
        parser.add_argument("--max-duty", type=float, default=0.4, help="at most 0.9")
        parser.add_argument("--wheels", default=",".join(WHEELS), help="for example br,fl")
        args = parser.parse_args(argv)
        wheels = tuple(w.strip() for w in args.wheels.split(",") if w.strip())
        if not wheels or set(wheels) - set(WHEELS):
            parser.error(f"--wheels takes some of {','.join(WHEELS)}")
        if not 0.0 < args.max_duty <= MAX_DUTY_CAP:
            parser.error(f"--max-duty is above 0 and at most {MAX_DUTY_CAP}")
        return args, wheels

    @staticmethod
    def setpoint_limits():
        limits = RoverValues.limits()
        radius = GeometryLoader.load(GeometryLoader.default_path()).wheel_radius
        return SetpointLimits(limits["steer_limit"], limits["max_speed"] / radius)

    def run(self, argv):
        args, wheels = self.arguments(argv)
        config = ConfigLoader(REPO / "configs").load()
        frames = {w: WheelFrames(config, w) for w in wheels}
        rclpy.init()
        node = BenchNode(WheelBook(wheels), frames, CommandSigns.load())
        root = tk.Tk()
        window = BenchWindow(
            root,
            node,
            wheels,
            DutySchedule(DutyLimits(max_duty=args.max_duty)),
            SetpointBook(self.setpoint_limits()),
            PiSensorCheck(args.pi) if args.pi else None,
        )
        window.tick()
        try:
            root.mainloop()
        finally:
            window.send_last_zeros()  # also after Ctrl+C in the terminal
            node.destroy_node()
            rclpy.try_shutdown()


def main():
    BenchApp().run(sys.argv[1:])


if __name__ == "__main__":
    main()
