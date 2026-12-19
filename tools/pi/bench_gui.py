#!/usr/bin/env python3
"""Run any board by hand from one window: the wheels, the wrist, the base and the ODrive axes.

python3 tools/pi/bench_gui.py [--pi user@pi-address] [--max-duty 0.4] [--boards br,wrist]

Runs on the operator computer, in the Pi's ROS domain (export ROS_DOMAIN_ID=10), or on the Pi.
Running motors needs `~/rover.sh start boards` on the Pi, angle and speed of the wheels
`~/rover.sh start loops` (README.md here, section 7). --pi lets the Check sensors button ask a wheel
board for its AS5600, IMU and I2C state over SSH, which ROS does not carry.

The boxes, limits and rules are those of the dashboard's Bench and of F3 of the rover panel: it is
the same BenchSession, with the forms of configs/bench/boards.yaml. A run lasts its time and ends; a
setpoint holds until Stop. STOP ALL, Space or Escape stops every board; only a person engages the
brake, which cuts the loops' effort. A lost link: a wheel board stops its motors 200 ms after the
last motors frame, and the loops hold the wheels still 0.3 s after the last setpoint.
"""

import argparse
import os
import sys
import time
import tkinter as tk
from pathlib import Path

import rclpy

sys.path.insert(1, str(Path(__file__).resolve().parents[1]))  # tools/, for connect
from bench.bench_parts import BenchParts
from bench.pi_sensor_check import PiSensorCheck
from bench.wheel_frames import SENSOR_CHECK_TYPE
from up.bench_session import DUTY, LOOPS
from up.spinner import Spinner

REPO = Path(__file__).resolve().parents[2]
TEXT_PERIOD = 0.2  # s between refreshes of the readings
MAX_DUTY_CAP = 0.9  # max_duty of configs/mobility/targets/real_drive.yaml
COLUMNS = 4
RED = "#b3141f"


class BoardPanel:
    """One board's readings, its boxes and its buttons, as the session describes them."""

    def __init__(self, parent, board, window):
        self.board, self.window = board, window
        self.entries, self._shown = {}, None  # box name: tk.Entry; the boxes drawn now
        self.frame = tk.LabelFrame(parent, text=f" {board} ", font=("", 12, "bold"))
        self.text = tk.Label(self.frame, justify="left", anchor="nw", font=("TkFixedFont", 10))
        self.text.pack(fill="x", padx=6, pady=4)
        self.form = tk.Frame(self.frame)
        self.form.pack(fill="x", padx=6, pady=2)
        tools = tk.Frame(self.frame)
        tools.pack(fill="x", padx=6, pady=(0, 4))
        if window.checks(board):
            tk.Button(tools, text="Check sensors", command=lambda: window.check(board)).pack(
                side="left"
            )
        self.message = tk.Label(tools, fg=RED, anchor="w", wraplength=360, justify="left")
        self.message.pack(side="left", padx=6)

    def show(self, state):
        """state: the board's part of BenchSession.poll."""
        self.text.config(text="\n".join(state["lines"]))
        boxes = [(b["name"], b["unit"], b["default"]) for b in state["boxes"]]
        if state["timed"]:
            boxes.append(("seconds", "s", state["seconds"]))
        if boxes != self._shown:
            self._shown = boxes
            self._draw(boxes, state["timed"])

    def _draw(self, boxes, timed):
        for child in self.form.winfo_children():
            child.destroy()
        self.entries = {}
        for col, (name, unit, value) in enumerate(boxes):
            tk.Label(self.form, text=f"{name} {unit}").grid(row=0, column=2 * col, sticky="e")
            entry = tk.Entry(self.form, width=6)
            entry.insert(0, f"{value:g}")
            entry.grid(row=0, column=2 * col + 1, padx=(2, 8))
            self.entries[name] = entry
        bar = tk.Frame(self.form)
        bar.grid(row=1, column=0, columnspan=2 * len(boxes), sticky="w", pady=2)
        names = [name for name, _, _ in boxes if not (timed and name == "seconds")]
        choices = [(name, [name]) for name in names] if len(names) > 1 else []
        for text, chosen in [*choices, ("both" if choices else "run", names)]:
            tk.Button(bar, text=text, command=lambda c=chosen: self._run(c)).pack(side="left")
        tk.Button(
            bar, text="Stop", bg=RED, fg="white", command=lambda: self.window.stop(self.board)
        ).pack(side="left", padx=(6, 0))

    def _number(self, name):
        text = self.entries[name].get().strip()
        try:
            return float(text)
        except ValueError:
            raise ValueError(f"{name}: '{text}' is not a number") from None

    def _run(self, names):
        try:
            seconds = self._number("seconds") if "seconds" in self.entries else None
            self.window.run(self.board, {n: self._number(n) for n in names}, seconds)
        except ValueError as problem:
            self.say(str(problem))
            return
        self.say("")

    def say(self, words):
        self.message.config(text=words)


class BenchWindow:
    """The whole window: brake bar, mode, and one panel per board."""

    def __init__(self, root, node, parts, sensor_check):
        self.root, self.node, self.parts = root, node, parts
        self.sensor_check = sensor_check
        self.session = parts.session(lambda: node, lambda _: None)
        self.spinner = Spinner()
        self.spinner.add_node(node)
        self.mode = tk.StringVar(value=DUTY)
        self.next_text = 0.0
        root.title("Bench")
        root.protocol("WM_DELETE_WINDOW", self.close)
        for key in ("<space>", "<Escape>"):
            root.bind(key, lambda _e: self.session.stop_all())
        self._top_bar()
        grid = tk.Frame(root)
        grid.pack(fill="both", expand=True, padx=6, pady=6)
        self.panels = {}
        for i, board in enumerate(parts.forms):
            panel = BoardPanel(grid, board, self)
            panel.frame.grid(row=i // COLUMNS, column=i % COLUMNS, sticky="nsew", padx=4, pady=4)
            self.panels[board] = panel

    def _top_bar(self):
        bar = tk.Frame(self.root)
        bar.pack(fill="x", padx=6, pady=(6, 0))
        tk.Button(
            bar,
            text="STOP ALL (Space)",
            bg=RED,
            fg="white",
            font=("", 12, "bold"),
            command=lambda: self.session.stop_all(),
        ).pack(side="left")
        for text, mode in (("Duty", DUTY), ("Wheels by angle and speed", LOOPS)):
            tk.Radiobutton(bar, text=text, value=mode, variable=self.mode).pack(side="left", padx=6)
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
    def run(self, board, values, seconds):
        """ValueError with the reason when refused."""
        self.session.run(board, values, seconds)

    def stop(self, board):
        self.session.stop(board)

    def checks(self, board):
        """True for a board that answers a sensor check."""
        return board in self.node.frames

    def check(self, board):
        if self.sensor_check is None:
            self.panels[board].say("start the window with --pi user@pi-address to check sensors")
            return
        self.session.check(
            board,
            lambda frames, answer: self.sensor_check.start(
                frames.can_id(SENSOR_CHECK_TYPE), answer
            ),
        )

    # -- loop ----------------------------------------------------------------------------------
    def tick(self):
        with self.session.lock:
            self.spinner.round()
        now = time.monotonic()
        if now >= self.next_text:
            self.next_text = now + TEXT_PERIOD
            self._show(self.session.poll(self.mode.get()))
        self.session.tick(now)
        self.root.after(5, self.tick)

    def _show(self, state):
        brake = {None: "brake: not heard", True: "BRAKE ENGAGED", False: "brake released"}
        answer = state["brake_answer"]
        self.brake_text.config(
            text=brake[state["brake"]] + (f"  ({answer})" if answer else ""),
            fg=RED if state["brake"] is not False else "#1b7a1b",
        )
        blocker = state["blocker"]
        self.banner.config(text=blocker, bg=RED if blocker else self.root.cget("bg"))
        for board, panel in self.panels.items():
            panel.show(state["boards"][board])

    def close(self):
        self.session.shut()  # sends the zeros of the runs that were going
        self.root.destroy()


class BenchApp:
    """Reads the arguments and the rover's values, then runs the window."""

    @staticmethod
    def arguments(argv):
        parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
        parser.add_argument("--pi", default=os.environ.get("PI", ""), help="user@pi-address")
        parser.add_argument("--max-duty", type=float, help="of a wheel, at most 0.9")
        parser.add_argument("--boards", "--wheels", default="", help="for example br,wrist")
        args = parser.parse_args(argv)
        boards = tuple(b.strip() for b in args.boards.split(",") if b.strip()) or None
        if args.max_duty is not None and not 0.0 < args.max_duty <= MAX_DUTY_CAP:
            parser.error(f"--max-duty is above 0 and at most {MAX_DUTY_CAP}")
        return args, boards, parser

    def run(self, argv):
        args, boards, parser = self.arguments(argv)
        parts = BenchParts(REPO / "configs", args.max_duty, boards)
        unknown = set(boards or ()) - set(parts.forms)
        if unknown:
            parser.error(f"no board {', '.join(sorted(unknown))} in configs/bench/boards.yaml")
        rclpy.init()
        node = parts.node()
        root = tk.Tk()
        window = BenchWindow(root, node, parts, PiSensorCheck(args.pi) if args.pi else None)
        window.tick()
        try:
            root.mainloop()
        finally:
            window.session.shut()  # also after Ctrl+C in the terminal
            window.spinner.close()
            node.destroy_node()
            rclpy.try_shutdown()


def main():
    BenchApp().run(sys.argv[1:])


if __name__ == "__main__":
    main()
