"""Compare a board's configuration header, its board.yaml and the ROS YAML."""

import math
import re

import yaml

from board_tests.codec import Layout

DEFINE = re.compile(r"^[ \t]*#[ \t]*define[ \t]+(\w+)[ \t]+([^\n]+)$", re.MULTILINE)
COMMENT = re.compile(r"//[^\n]*|/\*.*?\*/", re.DOTALL)
NUMBER = re.compile(r"^-?(0[xX][0-9a-fA-F]+[uUlL]*|(\d+\.?\d*|\.\d+)([eE]-?\d+)?[uUlLfF]*)$")


def value_of(text):
    """A number for a C literal, otherwise the text itself without quotes."""
    text = text.strip()
    while text.startswith("(") and text.endswith(")"):
        text = text[1:-1].strip()
    if not NUMBER.match(text):
        return text.strip('"')
    if "x" in text.lower():
        return int(text.rstrip("uUlL"), 16)
    digits = text.rstrip("uUlLfF")
    return float(digits) if any(c in digits for c in ".eE") else int(digits)


def defines(header_text):
    found = DEFINE.findall(COMMENT.sub("", header_text))
    return {name: value_of(text) for name, text in found}


def lookup(root, file, key):
    data = yaml.safe_load((root / file).read_text(encoding="utf-8"))
    for part in key.split("."):
        data = data[part]
    return data


def same(a, b):
    if isinstance(a, int | float) and isinstance(b, int | float):
        return math.isclose(a, b, rel_tol=1e-9, abs_tol=1e-12)
    return a == b


class SettingsCheck:
    """SettingsCheck(board, repository_root).problems() -> [] when all three agree."""

    def __init__(self, board, root):
        self._board, self._root = board, root

    def problems(self):
        return self._header() + self._ros() + self._required() + self._messages()

    def _value(self, name):
        return self._board.settings[name]["value"]

    def _header(self):
        header = defines((self._board.folder / self._board.header).read_text(encoding="utf-8"))
        names = self._board.settings
        found = [f"{n}: not in board.yaml" for n in header if n not in names]
        found += [f"{n}: not in the header" for n in names if n not in header]
        found += [
            f"{n}: header {header[n]}, board.yaml {self._value(n)}"
            for n in names
            if n in header and not same(header[n], self._value(n))
        ]
        return found

    def _differs(self, name, ros_value, where):
        if same(self._value(name), ros_value):
            return []
        return [f"{name}: ROS {where} gives {ros_value}, board.yaml {self._value(name)}"]

    def _ros(self):
        found = []
        for name, setting in self._board.settings.items():
            ref = setting.get("ros")
            if ref:
                value = lookup(self._root, ref["file"], ref["key"])
                factor = ref.get("factor", 1)
                found += self._differs(name, value * factor if factor != 1 else value, ref["key"])
        return found

    def _required(self):
        """Values that have to be compared with ROS: leaving one out would pass unseen."""
        # `commands: false` in board.yaml: a board that only sends has no command timeout
        takes_commands = self._board.data.get("commands", True)
        needed = ["COMMAND_TIMEOUT_MS"] if takes_commands else []
        needed += ["NODE_ID"] if self._board.link == "can" else []
        return [
            f"{n}: needed in board.yaml with its ros: place"
            for n in needed
            if not (self._board.settings.get(n) or {}).get("ros")
        ]

    def _messages(self):
        """<MESSAGE>_TYPE, _LENGTH and _<FIELD>_SCALE have to be the ROS layout's."""
        found = []
        for message in self._board.messages:
            layout = Layout.of(self._board, self._root, message)
            prefix = message.upper()
            wanted = {f"{prefix}_TYPE": layout.type, f"{prefix}_LENGTH": layout.length}
            for field in layout.fields:
                if field.scale != 1:
                    wanted[f"{prefix}_{field.name.upper()}_SCALE"] = field.scale
            for name, value in wanted.items():
                if name in self._board.settings:
                    found += self._differs(name, value, f"message {message}")
                else:
                    found.append(f"{name}: needed in board.yaml, ROS gives {value}")
        return found
