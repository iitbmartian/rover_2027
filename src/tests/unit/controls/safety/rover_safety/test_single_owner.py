"""The stop state has one owner and one way in: the request service of the estop node.

Nothing else in the product code publishes `safety/estop`, and the node changes its latch only
from the service callback, so a dashboard that calls the service is the only way to stop or release.

The scan reads each file as a whole, so a publisher that spreads over several lines, or a Unity
call with the topic on a later line, is found. The scan itself is tested on a copy of the Unity
bridge with a second publisher put in.
"""

import ast
import re
from pathlib import Path

import pytest

pytestmark = pytest.mark.unit

REPO = Path(__file__).resolve().parents[6]
OWNER = (
    REPO
    / "src"
    / "controls"
    / "safety"
    / "rover_safety"
    / "rover_safety"
    / "estop"
    / "estop_node.py"
)
BRIDGE = (
    REPO
    / "src"
    / "simulation"
    / "rover_unity"
    / "project"
    / "Assets"
    / "Scripts"
    / "CoupledDiff"
    / "MobilityBridge.cs"
)
# the stop topic as code names it: the string, the constants and the Unity field
STATE = re.compile(r"""safety/estop['"]|\bESTOP\b|\bESTOP_TOPIC\b|estop_topic|estopTopic""")
# what makes a publisher in ROS 2 (Python and C++), in the ROS-TCP connector (C#) and in the bridge
PUBLISHING = re.compile(
    r"\b(create_publisher|create_generic_publisher|advertise|Publisher|RegisterPublisher|Publish)"
    r"\s*(<[^<>()]*>)?\s*\("
)
SKIPPED = ("/tests/", "/project/", "/build/", "/install/", "/.git/")


def product_sources():
    for folder in ("src", "tools"):
        for path in (REPO / folder).rglob("*"):
            posix = path.as_posix()
            if path.suffix not in {".py", ".cpp", ".hpp", ".cs"} or any(
                s in posix for s in SKIPPED
            ):
                continue
            yield path


def publishing_calls(text):
    """(line, call text) of every publisher call, from the start of its line to its closing paren,
    so an assignment target and arguments on later lines are part of it."""
    for found in PUBLISHING.finditer(text):
        depth, end = 0, found.end() - 1
        for end in range(found.end() - 1, len(text)):
            depth += (text[end] == "(") - (text[end] == ")")
            if depth == 0:
                break
        start = text.rfind("\n", 0, found.start()) + 1
        yield text.count("\n", 0, found.start()) + 1, text[start : end + 1]


def stop_publishers(text):
    """The lines of `text` where a publisher is made or used on the stop topic."""
    return [line for line, call in publishing_calls(text) if STATE.search(call)]


def test_only_the_estop_node_publishes_the_stop_state():
    offenders = []
    for path in product_sources():
        if path == OWNER:
            continue
        for line in stop_publishers(path.read_text(encoding="utf-8")):
            offenders.append(f"{path.relative_to(REPO).as_posix()}:{line}")
    assert not offenders, f"publishes the stop state outside the estop node: {offenders}"


def test_the_unity_bridge_only_listens_to_the_stop_state():
    text = BRIDGE.read_text(encoding="utf-8")
    assert "estopTopic" in text  # the scan is looking at the right file
    assert stop_publishers(text) == [], "MobilityBridge.cs publishes on estopTopic"
    assert re.search(r"Subscribe\s*<\s*BoolMsg\s*>\s*\(\s*estopTopic", text)


def test_no_other_unity_script_publishes_the_stop_state():
    scripts = (REPO / "src" / "simulation" / "rover_unity" / "project").rglob("*.cs")
    offenders = [p.name for p in scripts if stop_publishers(p.read_text(encoding="utf-8"))]
    assert offenders == []


@pytest.mark.parametrize(
    ("suffix", "second"),
    [
        (".cs", "        ros.RegisterPublisher<BoolMsg>(\n            estopTopic);\n"),
        (".cs", "        ros.Publish(\n            estopTopic,\n            new BoolMsg(true));\n"),
        (".py", "pub = node.create_publisher(\n    Bool,\n    ESTOP,\n    10,\n)\n"),
        (".cpp", 'auto p = create_publisher<std_msgs::msg::Bool>(\n    "safety/estop", 10);\n'),
    ],
)
def test_the_scan_finds_a_second_publisher_put_into_a_copy(tmp_path, suffix, second):
    if suffix == ".cs":
        original = BRIDGE.read_text(encoding="utf-8")
    else:
        original = "void f() {}\n" if suffix == ".cpp" else "x = 1\n"
    copy = tmp_path / f"copy{suffix}"
    copy.write_text(original, encoding="utf-8")
    assert stop_publishers(copy.read_text(encoding="utf-8")) == []  # the copy is clean
    copy.write_text(original + "\n" + second, encoding="utf-8")
    assert stop_publishers(copy.read_text(encoding="utf-8")) != []
    copy.unlink()  # the temp copy is gone again


def test_the_latch_changes_only_in_the_service_callback():
    tree = ast.parse(OWNER.read_text(encoding="utf-8"))
    callers = set()
    for function in ast.walk(tree):
        if isinstance(function, ast.FunctionDef):
            for call in ast.walk(function):
                if (
                    isinstance(call, ast.Call)
                    and isinstance(call.func, ast.Attribute)
                    and call.func.attr in {"request", "ask"}
                ):
                    callers.add(function.name)
    assert callers == {"on_request"}, f"the latch is changed in {sorted(callers)}"
