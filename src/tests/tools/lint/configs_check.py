#!/usr/bin/env python3
"""Check configs/, the one source of CAN and board configuration.

- Every file loads: no missing value, no key given twice, every board has a class.
- Node ids are unique on each bus, frames fit 8 bytes, fields fit their frame and their type.
- The rx, tx and health topics of a board are defaults.topics of can/boards.yaml and no other file
  of configs/ names them: names.yaml holds none, and a board follows the pattern.
- No CAN setting is defined outside configs/: ids, bus values, frames, field layouts, PWM range and
  bus timeouts in a package's YAML, or an interface name written into a script or Python file.
  Left out: src/tests, third party code, and the C++ fallback values of the nodes.
"""

import re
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
        return ConsistencyCheck(config).problems() + self._board_topics(config) + self._outside()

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
