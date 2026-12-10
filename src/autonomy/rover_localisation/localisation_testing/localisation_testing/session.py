"""Run the cases of a plan one after the other, each as its own program, and write the report.

The programs get a ROS domain of their own, kept to this machine: the comparison publishes cmd_vel,
which must never reach a real rover on the network.
"""

import json
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

from localisation_testing import noise
from localisation_testing.report import write_report

DOMAIN = 73  # ROS_DOMAIN_ID of the test runs
CANCEL_PATIENCE = 90.0  # s a cancelled case has to stop what it started


def base_path(case, out):
    """The base settings file of one run."""
    return Path(out).resolve() / f"{case.name}_base.yaml"


def case_command(case, selection, out):
    command = [sys.executable, "-u", "-m", "localisation_testing.run_case"]
    command += ["--kind", case.kind, "--world", case.world, "--setup", case.setup]
    command += ["--name", case.name, "--out", str(out), "--algorithm", *selection.algorithms]
    command += ["--base-config", str(base_path(case, out))]
    command += ["--simulator", selection.simulator, "--wheel-input", case.wheel_input]
    return command + (["--gui"] if selection.gui else [])


def run_environment(domain=DOMAIN):
    return {
        **os.environ,
        "ROS_DOMAIN_ID": str(domain),
        "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
    }


class Session:
    def __init__(self, cases, selection, out, command=case_command, domain=DOMAIN):
        self.cases, self.selection = list(cases), selection
        self.out = Path(out)
        self.command, self.domain = command, domain
        self.results = []
        self.cancelled = False
        self._process = None
        self._lock = threading.Lock()

    def run(self, tell=lambda kind, value: None):
        """Run every case, then write the report. Blocks. Returns the paths of the report files.

        tell(kind, value) is called with ("case", (number, of, case)), ("line", text),
        ("result", result) and ("report", paths).
        """
        data = self.out / "runs"
        data.mkdir(parents=True, exist_ok=True)
        started = time.monotonic()
        for number, case in enumerate(self.cases, 1):
            if self.cancelled:
                break
            tell("case", (number, len(self.cases), case))
            result = self._run_case(case, data, tell)
            if result is not None:
                self.results.append(result)
                tell("result", result)
        info = {
            "algorithms": list(self.selection.algorithms),
            "worlds": list(self.selection.worlds),
            "setups": list(self.selection.setups),
            "quick": list(self.selection.quick),
            "repeats": self.selection.repeats,
            "gui": self.selection.gui,
            "simulator": self.selection.simulator,
            "wheel_inputs": list(self.selection.wheel_inputs),
            "noise": noise.defaults() | noise.check(self.selection.noise),
            "noise_changed": sorted(dict(self.selection.noise)),
            "planned": len(self.cases),
            "cancelled": self.cancelled,
            "total_s": time.monotonic() - started,
        }
        paths = write_report(self.results, info, self.out)
        tell("report", paths)
        return paths

    def cancel(self):
        """Stop after cleaning up the running case. Safe to call from another thread, and twice."""
        with self._lock:
            if self.cancelled:
                return
            self.cancelled = True
            process = self._process
        if process is not None and process.poll() is None:
            process.send_signal(signal.SIGINT)
            watchdog = threading.Timer(CANCEL_PATIENCE, self._kill, (process,))
            watchdog.daemon = True
            watchdog.start()

    @staticmethod
    def _kill(process):
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGKILL)

    def _run_case(self, case, data, tell):
        """The result of a case, a result with "error" if it failed, None if it was cancelled."""
        noise.write(base_path(case, data), self.selection.noise)
        with self._lock:
            if self.cancelled:
                return None
            self._process = process = subprocess.Popen(
                self.command(case, self.selection, data),
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                start_new_session=True,
                env=run_environment(self.domain),
            )
        tail = []
        for line in process.stdout:
            tail = [*tail[-14:], line.rstrip()]
            tell("line", line.rstrip())
        code = process.wait()
        path = data / f"{case.name}.json"
        if code == 0 and path.exists():
            result = json.loads(path.read_text())
        elif self.cancelled:
            return None
        else:
            result = {
                "kind": case.kind,
                "world": case.world,
                "setup": case.setup,
                "wheel_input": case.wheel_input,
                "algorithms": list(self.selection.algorithms),
                "error": "\n".join(tail) or f"exit code {code}",
            }
        result["repeat"] = case.repeat
        result["wheel_input"] = case.wheel_input
        path.write_text(json.dumps(result, indent=1))
        return result
