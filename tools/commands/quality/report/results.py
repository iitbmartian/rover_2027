"""What a run left behind: its test results and the state of the tree."""

import subprocess
import xml.etree.ElementTree as ET
from dataclasses import dataclass, replace


@dataclass(frozen=True)
class Case:
    package: str
    name: str
    outcome: str  # passed, failed or skipped
    reason: str = ""
    retried: bool = False


class JunitResults:
    """The result files run_layer.py writes: <package>-<layer>.xml and -retry.xml."""

    def __init__(self, folder, layer):
        self._folder = folder
        self._layer = layer

    @property
    def files(self) -> list:
        tags = (f"*-{self._layer}.xml", f"*-{self._layer}-retry.xml")
        return [path for tag in tags for path in sorted(self._folder.glob(tag))]

    def cases(self) -> tuple:
        found = {}
        for path in self.files:  # first runs, then retries, which decide the outcome
            package = path.name.split(f"-{self._layer}")[0]
            for element in ET.parse(path).getroot().iter("testcase"):
                case = self._case(package, element)
                retried = path.stem.endswith("-retry")
                found[package, case.name] = replace(case, retried=retried)
        return tuple(found.values())

    @staticmethod
    def _case(package, element):
        name = f"{element.get('classname')}::{element.get('name')}"
        if element.find("failure") is not None or element.find("error") is not None:
            return Case(package, name, "failed")
        skip = element.find("skipped")
        if skip is not None:
            return Case(package, name, "skipped", skip.get("message") or "")
        return Case(package, name, "passed")


@dataclass(frozen=True)
class TreeState:
    commit: str
    branch: str
    changes: tuple  # lines of git status

    @classmethod
    def read(cls, repo):
        def git(*words):
            run = subprocess.run(["git", *words], cwd=repo, capture_output=True, text=True)
            return run.stdout.rstrip() if run.returncode == 0 else None

        status = git("status", "--porcelain")
        changes = ("git status failed",) if status is None else tuple(status.splitlines())
        branch = git("branch", "--show-current") or "detached"
        return cls(git("rev-parse", "HEAD") or "unknown", branch, changes)
