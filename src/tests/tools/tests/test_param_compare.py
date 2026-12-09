"""Compare of two dump folders: the diff text, the ignore list, the exit codes, the live dump."""

import json
import sys
from pathlib import Path

import pytest

TOOLS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS / "param_dump"))
import param_dump  # noqa: E402
from dump_compare import DumpComparer  # noqa: E402
from dump_live import LiveDump  # noqa: E402

pytestmark = pytest.mark.unit


def dump(folder, target="mock", nodes=None):
    folder.mkdir(parents=True, exist_ok=True)
    body = {"target": target, "mode": "static", "nodes": nodes or {}}
    (folder / f"{target}.json").write_text(json.dumps(body), encoding="utf-8")
    return folder


def node(**values):
    return {
        "parameters": {k: v for k, v in values.items()},
        "origins": dict.fromkeys(values, "f.yaml"),
    }


def pair(tmp_path, before, after):
    return dump(tmp_path / "before", nodes=before), dump(tmp_path / "after", nodes=after)


def test_equal_dumps_have_no_difference(tmp_path):
    a, b = pair(tmp_path, {"/estop": node(x=1)}, {"/estop": node(x=1)})
    assert DumpComparer().compare(a, b).empty


def test_changed_added_and_removed_values_are_found(tmp_path):
    a, b = pair(tmp_path, {"/estop": node(x=1, y=1)}, {"/estop": node(x=2, z=3)})
    text = "\n".join(DumpComparer().compare(a, b).lines())
    assert "changed mock /estop x: 1 -> 2" in text
    assert "removed mock /estop y: 1" in text
    assert "added mock /estop z: 3" in text
    assert "f.yaml" in text  # the file the value comes from


def test_a_missing_node_is_removed_or_added(tmp_path):
    a, b = pair(tmp_path, {"/gone": node(x=1)}, {"/new": node(x=1)})
    text = "\n".join(DumpComparer().compare(a, b).lines())
    assert "removed mock /gone x" in text
    assert "added mock /new x" in text


def test_a_missing_target_file_is_a_difference(tmp_path):
    a = dump(tmp_path / "before")
    (tmp_path / "after").mkdir()
    assert not DumpComparer().compare(a, tmp_path / "after").empty


def test_the_ignore_list_skips_a_node_or_a_value(tmp_path):
    a, b = pair(tmp_path, {"/old": node(x=1), "/estop": node(x=1, y=1)}, {"/estop": node(x=2, y=2)})
    diff = DumpComparer(ignore=["/old", "/estop:x"]).compare(a, b)
    text = "\n".join(diff.lines())
    assert "/old" not in text and "estop x" not in text
    assert "y: 1 -> 2" in text


def test_the_ignore_list_takes_wildcards(tmp_path):
    a, b = pair(tmp_path, {"/estop": node(use_sim_time=False)}, {"/estop": node(use_sim_time=True)})
    assert DumpComparer(ignore=["*:use_sim_time"]).compare(a, b).empty


def test_exit_codes(tmp_path, capsys):
    a, b = pair(tmp_path, {"/estop": node(x=1)}, {"/estop": node(x=2)})
    assert param_dump.main(["compare", str(a), str(b)]) == 1
    assert "changed" in capsys.readouterr().out
    assert param_dump.main(["compare", str(a), str(b), "--ignore", "/estop"]) == 0
    assert param_dump.main(["compare", str(a), str(a)]) == 0


def test_an_unreadable_folder_exits_two(tmp_path):
    assert param_dump.main(["compare", str(tmp_path / "no"), str(tmp_path / "nope")]) == 2


def test_the_live_dump_reads_each_node_through_a_runner(tmp_path):
    answers = {
        ("ros2", "node", "list"): "/estop\n/twist_mux\n",
        (
            "ros2",
            "param",
            "dump",
            "/estop",
        ): "/estop:\n  ros__parameters:\n    a: 1\n    q:\n      d: 2\n",
        ("ros2", "param", "dump", "/twist_mux"): "/twist_mux:\n  ros__parameters:\n    b: true\n",
    }
    result = LiveDump(lambda cmd: answers[tuple(cmd)]).dump("mock")
    assert result["mode"] == "live"
    assert result["nodes"]["/estop"]["parameters"] == {"a": 1, "q.d": 2}
    assert result["nodes"]["/twist_mux"]["parameters"] == {"b": True}
