#!/usr/bin/env python3
"""Compare the repository with src/tests/ros2/system/interfaces.yaml, the one list of names.

Every topic and service name of a contract.yaml, a names.yaml (of a package, and the two of the
drive stack in configs/mobility) and a system expectations.yaml that the list covers has the listed
type. Names under its prefixes are all listed.
"""

import sys
from pathlib import Path

import yaml
from contract_check import source_files

REPO = Path(__file__).resolve().parents[4]
sys.path.append(str(REPO / "src" / "tests" / "support" / "rover_test_utils" / "rover_test_utils"))
from interfaces import InterfaceList  # noqa: E402

LIST = "src/tests/ros2/system/interfaces.yaml"
DRIVE_NAMES = ("configs/mobility/names.yaml", "configs/mobility/nodes/names.yaml")


class InterfaceCheck:
    def __init__(self, root):
        self._root = Path(root)

    def problems(self):
        names = InterfaceList.load(self._root / LIST)
        found = []
        for where, name, kind in self._used():
            found += [f"{where}: {problem}" for problem in names.name_problems(name, kind)]
        return sorted(set(found))

    def _read(self, path):
        where = path.relative_to(self._root).as_posix()
        return where, yaml.safe_load(path.read_text(encoding="utf-8")) or {}

    def _used(self):
        """(file, name, type or None) of every topic and service name the files give."""
        for path in source_files(self._root, "contract.yaml"):
            where, data = self._read(path)
            for section in ("subscribes", "publishes", "services"):
                for entry in data.get(section) or []:
                    yield where, entry.get("topic") or entry["name"], entry.get("type")
        for path in [*source_files(self._root, "config/names.yaml"), *self._drive_names()]:
            where, data = self._read(path)
            for name in self._exact_names(data):
                yield where, name, None
        for path in sorted((self._root / "src/tests/ros2/system").glob("*/expectations.yaml")):
            where, data = self._read(path)
            for entry in [*(data.get("topics") or []), *(data.get("services") or [])]:
                yield where, entry["name"], entry["type"]

    def _drive_names(self):
        paths = [self._root / name for name in DRIVE_NAMES]
        return [path for path in paths if path.is_file()]

    def _exact_names(self, data):
        """The names on the right of a names file, in any of its two shapes."""
        for key, value in data.items():
            if isinstance(value, dict):
                yield from self._exact_names(value)
            elif isinstance(value, str) and (key.endswith("topic") or "/" in value or "_" in value):
                if key != "frame_id":
                    yield value


def main():
    errors = InterfaceCheck(REPO).problems()
    for e in errors:
        print("interface_check:", e)
    print(f"interface_check: {len(errors)} problems")
    if errors:
        print(f"fix: use the listed name, or change {LIST} with the code that moves it")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
