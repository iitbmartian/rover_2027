"""The window of the localisation tests: choose, run, watch, open the report.

Only widgets here. What is chosen becomes a plan (plan.py), which a Session (session.py) runs in a
thread of its own, telling this window what happens through a queue.
"""

import os
import queue
import signal
import subprocess
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

from localisation_testing import noise
from localisation_testing.filters import ALGORITHMS
from localisation_testing.plan import QUICK, Selection, estimate_seconds, make_plan
from localisation_testing.report import duration, run_rows, text
from localisation_testing.scenarios import SETUPS
from localisation_testing.session import DOMAIN, Session
from localisation_testing.simulators import SIMULATORS

DEFAULT_ROOT = Path.home() / "localisation_results"
QUICK_TEXT = {
    "clean": "clean",
    "noisy": "noisy wheels",
    "bias": "wheel radius 5 % off",
}
WHEEL_INPUT_TEXT = {
    "individual_wheels": "individual wheels",
    "wheel_odometry": "wheel odometry",
}
RESULT_COLUMNS = (
    ("case", 230), ("algorithm", 180), ("status", 100), ("rms m", 70), ("final m", 70),
    ("yaw deg", 70), ("cpu %", 60),
)  # fmt: skip


def setup_text(name):
    return name.replace("noisy_wheels", "noisy wheels").replace("_", " + ")


def default_folder(root=DEFAULT_ROOT):
    return str(Path(root) / time.strftime("%Y-%m-%d_%H-%M-%S"))


class App:
    def __init__(  # noqa: PLR0915 - the widgets of one window
        self, window, out="", domain=DOMAIN, session_factory=Session, simulator="gazebo"
    ):
        self.window, self.domain, self.session_factory = window, domain, session_factory
        self.simulator = simulator
        self.kind = SIMULATORS[simulator]
        self.session, self.thread, self.report = None, None, None
        self.events = queue.Queue()
        self.closing = False
        window.title(f"Rover localisation tests in {self.kind.label}")
        window.minsize(900, 820)
        window.protocol("WM_DELETE_WINDOW", self.close)

        choices = ttk.Frame(window, padding=6)
        choices.pack(fill="x")
        self.algorithms = self.checks(
            choices, 0, "Algorithms", {k: a.label for k, a in ALGORITHMS.items()}, ALGORITHMS
        )
        self.setups = self.checks(
            choices, 1, "Sensor setups", {k: setup_text(k) for k in SETUPS}, ["wheels_imu"]
        )
        worlds = self.kind.worlds
        self.worlds = self.checks(
            choices, 2, f"{self.kind.label} worlds", {w: w for w in worlds}, [worlds[0]]
        )
        self.quick = self.checks(
            choices, 3, "Quick tests (no Gazebo)", {q: QUICK_TEXT[q] for q in QUICK}, []
        )

        self.noise_defaults = noise.defaults()
        self.noise = self.noise_fields(window)

        options = ttk.Frame(window, padding=6)
        options.pack(fill="x")
        self.gui = tk.BooleanVar(window, False)
        if self.kind.window:
            ttk.Label(options, text=f"{self.kind.label}:").pack(side="left")
            ttk.Radiobutton(options, text="headless", variable=self.gui, value=False).pack(
                side="left"
            )
            ttk.Radiobutton(options, text="with graphics", variable=self.gui, value=True).pack(
                side="left"
            )
        else:
            ttk.Label(
                options,
                text="Start Unity yourself: each run waits for it to connect, press Play when "
                "the status says so.",
            ).pack(side="left")
        ttk.Label(options, text="   Wheel input:").pack(side="left")
        self.wheel_input = tk.StringVar(window, "individual_wheels")
        for value, label in WHEEL_INPUT_TEXT.items():
            ttk.Radiobutton(options, text=label, variable=self.wheel_input, value=value).pack(
                side="left"
            )
        ttk.Label(options, text="   Repeats:").pack(side="left")
        self.repeats = tk.StringVar(window, "1")
        ttk.Spinbox(options, from_=1, to=50, width=4, textvariable=self.repeats).pack(side="left")
        self.repeats.trace_add("write", lambda *_: self.describe())

        folder = ttk.Frame(window, padding=6)
        folder.pack(fill="x")
        ttk.Label(folder, text="Results in:").pack(side="left")
        self.folder = tk.StringVar(window, out or default_folder())
        self.own_folder = not out  # a new one for each session unless the user chose it
        entry = ttk.Entry(folder, textvariable=self.folder)
        entry.pack(side="left", fill="x", expand=True, padx=4)
        entry.bind("<Key>", lambda _: setattr(self, "own_folder", False))
        ttk.Button(folder, text="Browse", command=self.browse).pack(side="left")

        run = ttk.Frame(window, padding=6)
        run.pack(fill="x")
        self.start_button = ttk.Button(run, text="Start", command=self.start)
        self.start_button.pack(side="left")
        self.cancel_button = ttk.Button(run, text="Cancel", command=self.cancel, state="disabled")
        self.cancel_button.pack(side="left", padx=4)
        self.pdf_button = ttk.Button(
            run, text="Open report", state="disabled", command=self.open_report
        )
        self.pdf_button.pack(side="left")
        ttk.Button(run, text="Open folder", command=self.open_folder).pack(side="left", padx=4)
        self.summary = ttk.Label(run)
        self.summary.pack(side="right")

        self.progress = ttk.Progressbar(window, mode="determinate")
        self.progress.pack(fill="x", padx=6)
        self.status = ttk.Label(window, text="ready", padding=(6, 2))
        self.status.pack(fill="x")

        self.results = ttk.Treeview(window, columns=[c for c, _ in RESULT_COLUMNS], show="headings")
        for name, width in RESULT_COLUMNS:
            self.results.heading(name, text=name)
            self.results.column(name, width=width, anchor="w")
        self.results.pack(fill="both", expand=True, padx=6)
        self.log = tk.Text(window, height=8, state="disabled", font="TkFixedFont", wrap="none")
        self.log.pack(fill="both", padx=6, pady=6)
        self.describe()
        self.poll()

    def checks(self, parent, column, title, entries, chosen):
        frame = ttk.LabelFrame(parent, text=title, padding=6)
        frame.grid(row=0, column=column, sticky="nsew", padx=3)
        parent.columnconfigure(column, weight=1)
        variables = {}
        for key, label in entries.items():
            variables[key] = tk.BooleanVar(frame, key in chosen)
            ttk.Checkbutton(frame, text=label, variable=variables[key], command=self.describe).pack(
                anchor="w"
            )

        def everything():
            value = not all(v.get() for v in variables.values())
            for v in variables.values():
                v.set(value)
            self.describe()

        ttk.Button(frame, text="all / none", command=everything).pack(anchor="w", pady=(4, 0))
        return variables

    def noise_fields(self, window):
        """One entry per field of noise.FIELDS, filled with what the base file says."""
        frame = ttk.LabelFrame(window, text="Sensor noise (one standard deviation)", padding=6)
        frame.pack(fill="x", padx=9)
        variables = {}
        for number, (name, field) in enumerate(noise.FIELDS.items()):
            row, column = number // 2, 2 * (number % 2)
            ttk.Label(frame, text=field.label).grid(row=row, column=column, sticky="w", padx=3)
            variables[name] = tk.StringVar(frame, f"{self.noise_defaults[name]:g}")
            ttk.Entry(frame, width=12, textvariable=variables[name]).grid(
                row=row, column=column + 1, sticky="w", padx=(0, 18), pady=1
            )
            variables[name].trace_add("write", lambda *_: self.describe())
        rows = (len(noise.FIELDS) + 1) // 2
        ttk.Label(
            frame,
            text="Applies to these runs only, no file is changed. Wheel and steering noise act in "
            "the noisy setups. Gazebo gives the IMU\norientation without noise: its variances only "
            "change what the filters are told.",
        ).grid(row=rows, column=0, columnspan=3, sticky="w", padx=3, pady=(4, 0))
        ttk.Button(frame, text="reset", command=self.reset_noise).grid(
            row=rows, column=3, sticky="e"
        )
        return variables

    def reset_noise(self):
        for name, variable in self.noise.items():
            variable.set(f"{self.noise_defaults[name]:g}")

    def noise_changes(self):
        """The fields that differ from the base file, as typed."""
        shown = {name: f"{value:g}" for name, value in self.noise_defaults.items()}
        return tuple(
            (name, variable.get().strip())
            for name, variable in self.noise.items()
            if variable.get().strip() != shown[name]
        )

    def selection(self):
        def chosen(variables):
            return tuple(k for k, v in variables.items() if v.get())

        try:
            repeats = int(self.repeats.get())
        except ValueError:
            repeats = 0
        return Selection(
            algorithms=chosen(self.algorithms),
            worlds=chosen(self.worlds),
            setups=chosen(self.setups),
            quick=chosen(self.quick),
            repeats=repeats,
            gui=self.gui.get(),
            noise=self.noise_changes(),
            simulator=self.simulator,
            wheel_input=self.wheel_input.get(),
        )

    def describe(self):
        if not hasattr(self, "summary"):
            return
        try:
            cases = make_plan(self.selection())
        except ValueError as problem:
            self.summary.config(text=str(problem))
            return
        self.summary.config(text=f"{len(cases)} runs, about {duration(estimate_seconds(cases))}")

    def start(self):
        if self.thread is not None and self.thread.is_alive():
            return
        selection = self.selection()
        try:
            cases = make_plan(selection)
        except ValueError as problem:
            messagebox.showerror("Nothing to run", str(problem))
            return
        if self.own_folder:
            self.folder.set(default_folder())
        out = Path(self.folder.get()).expanduser()
        if (out / "report.pdf").exists():
            messagebox.showerror("Folder in use", f"{out} already holds a report, choose another")
            return
        try:
            out.mkdir(parents=True, exist_ok=True)
        except OSError as problem:
            messagebox.showerror("Folder", str(problem))
            return
        self.results.delete(*self.results.get_children())
        self.report = None
        self.progress.config(maximum=len(cases), value=0)
        self.start_button.config(state="disabled")
        self.cancel_button.config(state="normal")
        self.pdf_button.config(state="disabled")
        self.session = self.session_factory(cases, selection, out, domain=self.domain)
        self.thread = threading.Thread(target=self.work, args=(self.session,), daemon=True)
        self.thread.start()

    def work(self, session):
        try:
            session.run(lambda kind, value: self.events.put((kind, value)))
        except Exception as problem:  # shown in the window, which has to stay usable
            self.events.put(("error", repr(problem)))
        self.events.put(("end", None))

    def cancel(self):
        if self.session is not None:
            self.status.config(text="cancelling: stopping what the run started")
            self.cancel_button.config(state="disabled")
            self.session.cancel()

    def close(self):
        """Never leave a simulator running behind a closed window."""
        if self.thread is not None and self.thread.is_alive():
            self.closing = True
            self.cancel()
        else:
            self.window.destroy()

    def handle(self, kind, value):
        if kind == "case":
            number, total, case = value
            self.progress.config(value=number - 1)
            self.case = (
                f"run {number} of {total}: {case.world} / {case.setup}, repeat {case.repeat}"
            )
            self.status.config(text=self.case)
        elif kind == "line":
            if value.startswith("STAGE "):
                self.status.config(text=f"{self.case}: {value[6:]}")
            else:
                self.write(value)
        elif kind == "result":
            self.progress.step(1)
            for row in run_rows([value]):
                case = f"{row['world']} / {row['setup']} #{row['repeat']}"
                self.results.insert("", "end", values=(
                    case, ALGORITHMS[row["algorithm"]].label, row["status"], text(row.get("rms")),
                    text(row.get("final")), text(row.get("yaw_rms_deg"), 1),
                    text(row.get("cpu_percent"), 1),
                ))  # fmt: skip
        elif kind == "report":
            self.report = value
            self.write(f"report written: {value['report.pdf']}")
        elif kind == "error":
            self.write(value)
            messagebox.showerror("The session failed", value)
        elif kind == "end":
            cancelled = self.session.cancelled
            self.status.config(text="cancelled" if cancelled else "finished")
            self.start_button.config(state="normal")
            self.cancel_button.config(state="disabled")
            if self.report:
                self.pdf_button.config(state="normal")

    def write(self, line):
        self.log.config(state="normal")
        self.log.insert("end", line + "\n")
        self.log.delete("1.0", "end-500l")
        self.log.see("end")
        self.log.config(state="disabled")

    def poll(self):
        while not self.events.empty():
            self.handle(*self.events.get())
        if self.closing and not (self.thread and self.thread.is_alive()):
            self.window.destroy()
            return
        self.window.after(100, self.poll)

    def browse(self):
        chosen = filedialog.askdirectory(initialdir=str(Path.home()))
        if chosen:
            self.folder.set(chosen)
            self.own_folder = False

    def open(self, path):
        subprocess.Popen(["xdg-open", str(path)], start_new_session=True)

    def open_report(self):
        self.open(self.report["report.pdf"])

    def open_folder(self):
        folder = Path(self.folder.get()).expanduser()
        if folder.is_dir():
            self.open(folder)
        else:
            messagebox.showinfo("Folder", "nothing has been written there yet")


def main(out="", domain=DOMAIN, simulator="gazebo"):
    if not os.environ.get("DISPLAY") and not os.environ.get("WAYLAND_DISPLAY"):
        raise SystemExit("the test window needs a display; use compare_in_sim.py without one")
    window = tk.Tk()
    app = App(window, out, domain, simulator=simulator)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: app.close())
    window.mainloop()
    return 0
