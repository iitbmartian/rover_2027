"""Run the sim layer and write its report."""

import os
import time
from pathlib import PureWindowsPath

from .document import SimReport
from .results import JunitResults, TreeState


class SimRun:
    """Runs the sim layer and writes the report of that run."""

    def __init__(self, context, packages):
        self._context = context
        self._packages = packages

    def run(self, names, select) -> int:
        context = self._context
        results = JunitResults(context.path("results"), "sim")
        if not context.shell.dry_run:
            for old in results.files:
                old.unlink()
        command = [context.python, context.path("run_layer"), "sim", *select]
        code = context.ros.run(command, check=False)
        target = context.path("results") / context.settings.test.report
        if context.shell.dry_run:
            print(f"would write {target.relative_to(context.repo)}")
        else:
            self._write(target, names, code, results.cases())
        return code

    def _write(self, target, names, code, cases):
        command = " ".join(["./rover test sim --report", *names])
        tree = TreeState.read(self._context.repo)
        report = SimReport(command, code, cases, tree, self._not_run(names, cases))
        text = report.text(time.strftime("%Y-%m-%d %H:%M"))
        target.parent.mkdir(exist_ok=True)
        target.write_text(text, encoding="utf-8")
        print(f"\n{text}\nattach {self.shown(target)} to the pull request")

    def shown(self, target) -> str:
        """The report's path for the person: in the Windows checkout when run in the container."""
        relative = target.relative_to(self._context.repo)
        host = os.environ.get(self._context.settings.container.host_variable)
        return str(PureWindowsPath(host, relative)) if host else str(relative)

    def _not_run(self, names, cases):
        ran = {c.package for c in cases}
        missed = []
        for name in self._packages.with_tests("sim"):
            if names and name not in names:
                missed.append((f"{name} sim tests", "not selected on the command line"))
            elif name not in ran:
                missed.append((f"{name} sim tests", "produced no result, see the run log"))
        return (*missed, *self._context.settings.test.report_not_run.items())
