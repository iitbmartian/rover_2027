"""Every list in a parameter file has one type, as rcl reads it, or the node cannot start. Needs no
ROS: the rule of rcl_yaml_param_parser is applied to the YAML text.

rcl reads a bare y, n, yes, no, on and off as a boolean, so `[y, h]` is a boolean and a string, and
the whole file is refused with "Sequence should be of same type". It was how the keyboard file of
rover_teleop stopped every node that loads it. A list of integers and floats is refused as well.
"""

import re
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[5]
SKIPPED = {"third_party", "build", "install", "node_modules", ".git"}

TRUE = {"y", "Y", "yes", "Yes", "YES", "true", "True", "TRUE", "on", "On", "ON"}
FALSE = {"n", "N", "no", "No", "NO", "false", "False", "FALSE", "off", "Off", "OFF"}
INTEGER = re.compile(r"[-+]?(0|[1-9][0-9_]*)$")
FLOAT = re.compile(
    r"[-+]?(\.[0-9]+|[0-9][0-9_]*(\.[0-9]*)?)([eE][-+]?[0-9]+)?$|[-+]?\.(inf|Inf|INF)$"
)

pytestmark = pytest.mark.unit


def scalar_type(node):
    """bool, int, float or str, as rcl reads a scalar of the file."""
    if node.style in ("'", '"', "|", ">"):
        return "str"
    text = node.value
    if text in TRUE | FALSE:
        return "bool"
    if INTEGER.match(text):
        return "int"
    if FLOAT.match(text) or text in (".nan", ".NaN", ".NAN"):
        return "float"
    return "str"


def mixed_lists(text):
    """(line, types) of each list of the text that holds more than one type."""
    found = []
    pending = [yaml.compose(text)]
    while pending:
        node = pending.pop()
        if isinstance(node, yaml.MappingNode):
            pending.extend(v for _, v in node.value)
        elif isinstance(node, yaml.SequenceNode):
            types = {scalar_type(n) for n in node.value if isinstance(n, yaml.ScalarNode)}
            if len(types) > 1:
                found.append((node.start_mark.line + 1, sorted(types)))
    return found


def parameter_files():
    roots = [REPO / "src", REPO / "configs"]
    paths = [p for root in roots for p in root.rglob("*.yaml")]
    paths = [p for p in paths if not SKIPPED & set(p.relative_to(REPO).parts)]
    return sorted(p for p in paths if "ros__parameters" in p.read_text(encoding="utf-8"))


@pytest.mark.parametrize(
    "text,types",
    [
        ("a:\n  ros__parameters:\n    k: [y, h]\n", ["bool", "str"]),
        ("a:\n  ros__parameters:\n    k: [b, n]\n", ["bool", "str"]),
        ("a:\n  ros__parameters:\n    k: [1, 2.5]\n", ["float", "int"]),
        ("a:\n  ros__parameters:\n    k: [on, 'x']\n", ["bool", "str"]),
    ],
)
def test_a_list_of_mixed_types_is_found(text, types):
    assert [t for _, t in mixed_lists(text)] == [types]


@pytest.mark.parametrize(
    "text",
    [
        'k: ["y", "h"]\n',
        "k: [h, j]\n",
        "k: [1, 2, 3]\n",
        "k: [0.5, 1.0, -2e3]\n",
        "k: [true, false]\n",
        "k: []\n",
    ],
)
def test_a_list_of_one_type_passes(text):
    assert mixed_lists(text) == []


def test_there_are_parameter_files_to_check():
    assert len(parameter_files()) > 20


@pytest.mark.parametrize("path", parameter_files(), ids=lambda p: p.relative_to(REPO).as_posix())
def test_every_list_of_a_parameter_file_has_one_type(path):
    assert mixed_lists(path.read_text(encoding="utf-8")) == []
