"""The packages a narrowed run builds: the selected ones and what their tests need.

rover_tests lists every package as a test_depend, so `--packages-up-to` with it builds them all.
A narrowed build also ignores the packages outside this scope, which colcon then leaves out.
"""

import re
import xml.etree.ElementTree as ET

import dep_lint
import run_layer
import yaml

RUNNER = "rover_tests"  # installs the simulator checks and compiles the C++ suites
HELPERS = "rover_test_utils"  # the tests of the repository tools import it too
LAYERS = ("unit", "ros2", "sim")


class BuildScope:
    def __init__(self, root):
        self._tests = root / "src" / "tests"
        self._packages = dep_lint.load_packages(root)
        allow = self._tests / "tools" / "lint" / "dep_lint_allow.yaml"
        found = yaml.safe_load(allow.read_text(encoding="utf-8")) if allow.is_file() else {}
        self._undeclared = (found or {}).get("undeclared") or {}
        self._fakes = {p.stem: p for p in self._tests.glob("support/fakes/*.py")}

    def of(self, names):
        """(packages to build, packages to ignore) for the selected names."""
        wanted = set(names) | {RUNNER, HELPERS}
        for name in names:
            _, folder = self._packages[name]
            relative = dep_lint.mirror(self._tests.parent.parent, folder)
            for layer in LAYERS:
                wanted |= self._named(self._tests / layer / relative)
        for folder, uses in run_layer.system_suites(self._tests).values():
            if uses & set(names):
                wanted |= uses | self._named(folder) | self._named(folder.parent / "conftest.py")
        if any(RUNNER in self._named(self._tests / layer) for layer in self._suites(names)):
            wanted |= self._runner_runs()
        build = self._closure(wanted & set(self._packages))
        return sorted(build), sorted(set(self._packages) - build)

    def _suites(self, names):
        """Suite folders of the names, relative to src/tests."""
        for name in names:
            relative = dep_lint.mirror(self._tests.parent.parent, self._packages[name][1])
            yield from (f"{layer}/{relative.as_posix()}" for layer in LAYERS)

    def _runner_runs(self):
        """What the code installed by the runner needs when a test uses it."""
        manifest = ET.parse(self._packages[RUNNER][1] / "package.xml").getroot()
        return {d.text.strip() for d in manifest.findall("exec_depend")}

    def _named(self, place):
        """Packages mentioned by the files of a suite and by the fakes they reach. A mention in a
        comment counts: building one package too many is harmless, one too few loses a test."""
        todo = [place] if place.is_file() else [p for p in place.rglob("*") if p.is_file()]
        seen, found = set(), set()
        while todo:
            path = todo.pop()
            if path in seen or "__pycache__" in path.parts:
                continue
            seen.add(path)
            words = set(re.findall(r"\w+", path.read_text(encoding="utf-8", errors="replace")))
            found |= words & set(self._packages)
            todo += [self._fakes[w] for w in words & set(self._fakes)]
        return found

    def _closure(self, wanted):
        """wanted and every package they depend on. The runner's own list is left out."""
        todo, found = list(wanted), set(wanted)
        while todo:
            name = todo.pop()
            if name == RUNNER:
                continue
            needs = dep_lint.manifest(self._packages[name][1])
            needs |= set(self._undeclared.get(name, ()))
            more = (needs & set(self._packages)) - found
            found |= more
            todo += more
        return found
