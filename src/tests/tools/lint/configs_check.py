#!/usr/bin/env python3
"""Check configs/, the one source of CAN and board configuration.

- Every file loads: no missing value, no key given twice, every board has a class.
- Node ids are unique on each bus, frames fit 8 bytes, fields fit their frame and their type.
- The rx, tx and health topics of a board are defaults.topics of can/boards.yaml and no other file
  of configs/ names them: names.yaml holds none, and a board follows the pattern.
- No CAN setting is defined outside configs/: ids, bus values, frames, field layouts, PWM range and
  bus timeouts in a package's YAML, or an interface name written into a script or Python file.
  Left out: src/tests, third party code, and the C++ fallback values of the nodes.
- The removed part (REMOVED_PART) is in no file name or text outside firmware/, docs/plans,
  docs/test-reports and the firmware skills: the ROS side has none of it until a plan
  brings it back.
"""

import re
import subprocess
import sys
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))
from rover_configs import ConfigError, ConfigLoader, ConsistencyCheck  # noqa: E402

CAN_KEYS = {
    "node_id",
    "node_ids",
    "id_shift",
    "bitrate",
    "restart_ms",
    "txqueuelen",
    "pwm_max",
    "heartbeat_timeout",
    "readings_timeout",
    "cancels",
}
BOARD_TOPICS = ("rx", "tx", "health")  # of defaults.topics, in no other file
INTERFACE = re.compile(r"""(?:["']|=)v?can\d["']""")
SKIPPED = {"rover_configs", "tests", "third_party", "gz_ros2_control"}
# not settings: topic names and contracts
NOT_SETTINGS = {"contract.yaml"}
REMOVED_PART = re.compile("grip" + "per", re.IGNORECASE)
# where the removed part may still be named: the firmware, plans and reports, and this rule itself
REMOVED_PART_HOMES = (
    "firmware/",
    "docs/plans/",
    "docs/test-reports/",
    ".claude/skills/firmware/",
    "src/tests/tools/lint/configs_check.py",
    "src/tests/tools/tests/test_configs_check.py",
)
REMOVED_MESSAGE = "the gripper is removed from the ROS side"
NOT_TEXT_LIMIT = 2_000_000  # bytes; larger files are assets


class ConfigsCheck:
    """Lists the problems of the configs/ folder under `root`.

    Example:
        >>> ConfigsCheck(REPO).problems()  # doctest: +SKIP
        []
    """

    def __init__(self, root):
        self._repo = Path(root)
        self._root = self._repo / "configs"

    def problems(self):
        """One line per problem; a load error is the only line."""
        try:
            config = ConfigLoader(self._root).load()
        except ConfigError as error:
            return [f"configs/{error}"]
        return (
            ConsistencyCheck(config).problems()
            + self._board_topics(config)
            + self._outside()
            + self._removed_part()
        )

    def _board_topics(self, config):
        """The names file giving a topic that boards.yaml gives to every board."""
        path = self._root / "can" / "names.yaml"
        blocks = yaml.safe_load(path.read_text(encoding="utf-8"))
        patterns = {config.topic_pattern(key) for key in BOARD_TOPICS}
        return [
            f"configs/can/names.yaml: {block}.{key} is a board topic, it belongs in "
            "can/boards.yaml defaults.topics"
            for block, content in blocks.items()
            for key, value in content["ros__parameters"].items()
            if isinstance(value, str) and value in patterns
        ]

    def _files(self, *suffixes):
        for path in sorted((self._repo / "src").rglob("*")):
            relative = path.relative_to(self._repo)
            if path.suffix in suffixes and path.is_file() and not SKIPPED & set(relative.parts):
                yield path, relative.as_posix()

    def _repository_files(self):
        """The files git knows (tracked, or new and not ignored); all files when there is no git."""
        listed = subprocess.run(
            [
                "git",
                "-c",
                f"safe.directory={self._repo}",
                "ls-files",
                "-z",
                "--cached",
                "--others",
                "--exclude-standard",
            ],
            cwd=self._repo,
            capture_output=True,
            encoding="utf-8",
        )
        if listed.returncode:
            paths = [p for p in self._repo.rglob("*") if ".git" not in p.parts and p.is_file()]
            return [p.relative_to(self._repo).as_posix() for p in paths]
        return [n for n in listed.stdout.split("\0") if n and (self._repo / n).is_file()]

    def _removed_part(self):
        """The removed part named in a file name or in the text of a file outside its homes."""
        found = []
        for name in sorted(self._repository_files()):
            if name.startswith(REMOVED_PART_HOMES):
                continue
            path = self._repo / name
            if REMOVED_PART.search(name):
                found.append(f"{name}: {REMOVED_MESSAGE}")
            elif path.stat().st_size < NOT_TEXT_LIMIT:
                data = path.read_bytes()
                if b"\0" not in data[:8000]:
                    text = data.decode("utf-8", errors="replace")
                    for number, line in enumerate(text.splitlines(), 1):
                        if REMOVED_PART.search(line):
                            found.append(f"{name}:{number}: {REMOVED_MESSAGE}")
                            break
        return found

    def _outside(self):
        """CAN settings defined in the packages instead of configs/."""
        found = []
        for path, name in self._files(".yaml"):
            if path.parent.name == "config" and path.name not in NOT_SETTINGS:
                content = yaml.safe_load(path.read_text(encoding="utf-8"))
                found += [f"{name}: {what} belongs in configs/" for what in self._settings(content)]
        for path, name in self._files(".py", ".sh"):
            lines = path.read_text(encoding="utf-8", errors="replace").splitlines()
            found += [
                f"{name}:{n}: a CAN interface name, read it from configs/can/buses.yaml"
                for n, line in enumerate(lines, 1)
                if INTERFACE.search(line)
            ]
        return found

    def _settings(self, value, key=""):
        """What a YAML tree defines that configs/ owns, as short descriptions."""
        if not isinstance(value, dict):
            return []
        if isinstance(value.get("offset"), int) and "type" in value:
            return [f"field layout {key}"]
        if isinstance(value.get("type"), int) and "length" in value:
            return [f"frame {key}"]
        found = []
        for name, inner in value.items():
            channel = name == "channel" and re.fullmatch(r"v?can\d", str(inner))
            if name in CAN_KEYS or channel:
                found.append(f"{name}")
            else:
                found += self._settings(inner, name)
        return found


def main():
    errors = ConfigsCheck(REPO).problems()
    for e in errors:
        print("configs_check:", e)
    print(f"configs_check: {len(errors)} problems")
    if errors:
        print("fix: correct the file named, see configs/README.md for the format")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
