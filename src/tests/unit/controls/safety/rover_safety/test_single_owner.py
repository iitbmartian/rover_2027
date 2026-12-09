"""The stop state has one owner and one way in: the request service of the estop node.

Nothing else in the product code publishes `safety/estop`, and the node changes its latch only
from the service callback, so a dashboard that calls the service is the only way to stop or release.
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
STATE = re.compile(r"""safety/estop['"]|\bESTOP\b|estop_topic""")
PUBLISHING = re.compile(r"create_publisher|Publisher|Advertise|\.publish\(")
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


def test_only_the_estop_node_publishes_the_stop_state():
    offenders = []
    for path in product_sources():
        if path == OWNER:
            continue
        for number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
            if STATE.search(line) and PUBLISHING.search(line):
                offenders.append(f"{path.relative_to(REPO).as_posix()}:{number}")
    assert not offenders, f"publishes the stop state outside the estop node: {offenders}"


def test_the_unity_bridge_only_listens_to_the_stop_state():
    bridge = REPO / "src" / "simulation" / "rover_unity" / "project"
    for path in bridge.rglob("*.cs"):
        text = path.read_text(encoding="utf-8")
        if "estopTopic" in text:
            assert "Advertise" not in text.split("estopTopic")[1][:200]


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
