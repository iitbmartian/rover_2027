"""The Parameters page: what is in the tree, and what apply, save and restart do. No ROS."""

import sys
import threading
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "tools"))
from rover_node_kit.node.live_changes import LIVE as TAKES
from rover_node_kit.node.live_changes import Checks, ParameterTable

from params.file_values import FilesError, FileValue, FileValues
from params.file_watch import PLACES, FileWatch
from params.live_params import ABSENT, APPLIED, NOT_COPIED, REFUSED, RESTART, Answer, LiveParams
from params.param_page import CAN, CONFIG, LIVE, PROGRAM, ParamPage

pytestmark = pytest.mark.unit
REPO = Path(__file__).resolve().parents[4]
LOOPS = """loops:
  ros__parameters:
    steer: {kp: 2.5}  # duty per rad
    remote: false     # who runs the loops
"""
LIMITS = """/**:
  ros__parameters:
    top: 0.6  # m/s
"""
BOARDS = "boards:\n  fr: {node_id: 1}\n"


class Files:
    """The two nodes `loops` and `other`; other loads the limits and has no table."""

    def __init__(self, repo):
        self.repo, self.files = repo, {}

    def read(self):
        try:
            loops = yaml.safe_load((self.repo / "configs/loops.yaml").read_text())
            limits = yaml.safe_load((self.repo / "configs/limits.yaml").read_text())
        except yaml.YAMLError:
            raise FilesError("not valid YAML") from None
        own, top = loops["loops"]["ros__parameters"], limits["/**"]["ros__parameters"]["top"]
        if top > 1.0:
            raise FilesError("a settings file may only lower a limit")
        shared = {"top": FileValue(top, "configs/limits.yaml")}
        return {
            "loops": {
                "steer.kp": FileValue(own["steer"]["kp"], "configs/loops.yaml"),
                "remote": FileValue(own["remote"], "configs/loops.yaml"),
                "rate": FileValue(1.0, "launch argument"),
                **shared,
            },
            "other": dict(shared),
        }


class Nodes:
    def __init__(self):
        self.has, self.up = {"steer.kp": 2.5, "remote": False, "top": 0.6}, True

    def send(self, node, values):
        if not self.up:
            return dict.fromkeys(values, Answer(ABSENT, "off"))
        if "remote" in values:
            rest = {n: v for n, v in values.items() if n != "remote"}
            return {"remote": Answer(RESTART, "read at start only"), **self.send(node, rest)}
        if values.get("steer.kp") == 7.0:
            return {"steer.kp": Answer(REFUSED, "too much for this rover")}
        self.has.update(values)
        return dict.fromkeys(values, Answer(APPLIED))

    def read(self, node, names):
        return {n: self.has[n] for n in names if n in self.has} if self.up else None


class LoopsTable:
    @staticmethod
    def build():
        return ParameterTable(
            {
                "steer.kp": (TAKES, Checks.number("steer.kp", at_least=0.0)),
                "top": (TAKES, Checks.number("top", at_least=0.0)),
                "remote": Checks.at_start("remote"),
            }
        )


@pytest.fixture
def rig(tmp_path, monkeypatch):
    (tmp_path / "configs").mkdir()
    for name, text in (("loops", LOOPS), ("limits", LIMITS), ("boards", BOARDS)):
        (tmp_path / f"configs/{name}.yaml").write_text(text)
    monkeypatch.setitem(sys.modules, "fake_tables", SimpleNamespace(LoopsTable=LoopsTable))
    nodes, files, ended = Nodes(), Files(tmp_path), []
    pi = SimpleNamespace(files={}, problem="", now=0.0)

    def keep(path, before, after):
        if not pi.problem:
            pi.files[path] = after
        return pi.problem

    live = LiveParams(tmp_path, files, FileWatch(tmp_path), nodes, keep, clock=lambda: pi.now)
    config = {
        "places": [{"file": "configs/limits.yaml", "place": "Limits"}],
        "tables": {"loops": "fake_tables:LoopsTable"},
        "can_files": {"configs/boards.yaml": "CAN / Boards"},
    }
    page = ParamPage(
        tmp_path,
        live,
        files,
        nodes,
        lambda names: ended.append(names) or "",
        lambda: ended.append("CAN") or "",
        config,
    )
    by_name = {row.name: row.id for row in page.rows().values()}

    def change(**values):
        return [{"id": by_name[n.replace("__", ".")], "value": v} for n, v in values.items()]

    def text(name):
        return (tmp_path / f"configs/{name}.yaml").read_text()

    return SimpleNamespace(page=page, nodes=nodes, ended=ended, change=change, text=text, pi=pi)


def test_the_tree_has_each_value_once_with_its_meaning_and_kind(rig):
    rows = {r["name"]: r for r in rig.page.view()["rows"]}
    assert set(rows) == {"steer.kp", "remote", "top", "boards.fr.node_id"}  # no launch argument
    assert (rows["steer.kp"]["comment"], rows["steer.kp"]["kind"]) == ("duty per rad", LIVE)
    assert (rows["remote"]["kind"], rows["boards.fr.node_id"]["kind"]) == (PROGRAM, CAN)
    # `other` only loads the limits: the node that uses the value decides that it is live
    assert (rows["top"]["place"], rows["top"]["kind"], rows["top"]["nodes"]) == (
        "Limits",
        LIVE,
        ["loops"],
    )


def test_apply_reaches_the_rover_and_leaves_the_file(rig):
    assert rig.page.apply(rig.change(steer__kp=3))[0]["result"] == APPLIED
    assert rig.nodes.has["steer.kp"] == 3.0 and rig.text("loops") == LOOPS


def test_save_also_writes_the_file_and_nothing_else_in_it(rig):
    rig.page.save(rig.change(steer__kp=3.0, top=0.5))
    assert rig.text("loops") == LOOPS.replace("2.5", "3.0")
    assert rig.text("limits") == LIMITS.replace("0.6", "0.5") and rig.ended == []


def test_save_puts_the_file_on_the_rover_too_and_says_so(rig):
    (result,) = rig.page.save(rig.change(steer__kp=3.0))
    assert result["reason"] == "saved here and on the rover"
    assert rig.pi.files == {"configs/loops.yaml": rig.text("loops")}


def test_a_file_that_did_not_reach_the_rover_is_said_and_sent_when_it_answers(rig):
    rig.pi.problem = "no answer from pi@x"
    (result,) = rig.page.save(rig.change(steer__kp=3.0))
    assert result["result"] == NOT_COPIED and "saved here only: no answer" in result["reason"]
    rig.pi.now += 11.0
    assert "configs/loops.yaml" in rig.page.view()["waiting"] and rig.pi.files == {}
    rig.pi.problem = ""
    assert rig.page.view()["waiting"] != ""  # not before the next try
    rig.pi.now += 11.0
    assert rig.page.view()["waiting"] == ""
    assert rig.pi.files == {"configs/loops.yaml": rig.text("loops")}


def test_a_can_value_is_on_the_rover_before_the_can_system_restarts(rig):
    rig.page.restart(rig.change(boards__fr__node_id=12))
    assert rig.pi.files == {"configs/boards.yaml": rig.text("boards")} and rig.ended == ["CAN"]


def test_nothing_restarts_on_the_old_file(rig):
    rig.pi.problem = "no answer from pi@x"
    (result,) = rig.page.restart(rig.change(boards__fr__node_id=12))
    assert result["result"] == NOT_COPIED and "nothing restarted" in result["reason"]
    assert rig.ended == []


def test_what_the_rover_refuses_is_not_saved(rig):
    results = rig.page.save(rig.change(steer__kp=7.0, top=0.5))
    assert [r["result"] for r in results] == [REFUSED, APPLIED]
    assert rig.text("loops") == LOOPS and "0.5" in rig.text("limits")


def test_a_value_that_needs_a_restart_is_neither_applied_nor_saved(rig):
    for button in (rig.page.apply, rig.page.save):
        with pytest.raises(ValueError, match="needs a restart: remote"):
            button(rig.change(remote=True, steer__kp=3.0))
    assert rig.text("loops") == LOOPS and rig.nodes.has["steer.kp"] == 2.5


def test_apply_and_restart_saves_and_restarts_only_what_reads_it(rig):
    assert rig.page.restart(rig.change(remote=True, steer__kp=3.0))[0]["result"] == APPLIED
    assert rig.ended == [["loops"]] and "remote: true " in rig.text("loops")
    assert rig.nodes.has["steer.kp"] == 3.0


def test_a_can_id_restarts_the_can_system(rig):
    rig.page.restart(rig.change(boards__fr__node_id=12))
    assert rig.ended == ["CAN"] and rig.text("boards") == BOARDS.replace("1}", "12}")


def test_a_save_works_with_the_rover_off(rig):
    rig.nodes.up = False
    assert rig.page.save(rig.change(steer__kp=3.0))[0]["result"] == ABSENT
    assert "kp: 3.0" in rig.text("loops")


def test_a_limit_that_the_launch_would_refuse_leaves_every_file_as_it_was(rig):
    with pytest.raises(ValueError, match="only lower a limit"):
        rig.page.save(rig.change(top=2.0, steer__kp=3.0))
    assert rig.text("limits") == LIMITS and rig.text("loops") == LOOPS


@pytest.mark.parametrize(
    "values", [{"steer__kp": "3"}, {"steer__kp": -1.0}, {"remote": 1}, {"boards__fr__node_id": 1.5}]
)
def test_a_wrong_type_or_value_changes_nothing(rig, values):
    with pytest.raises(ValueError):
        rig.page.restart(rig.change(**values))
    assert rig.ended == [] and rig.text("loops") == LOOPS and rig.text("boards") == BOARDS


@pytest.fixture
def more(rig, tmp_path):
    """A file that no node of the page is known to read."""
    (tmp_path / "configs/joy").mkdir()
    file = tmp_path / "configs/joy/pad.yaml"
    file.write_text("joy_node:\n  ros__parameters:\n    rate: 20.0  # Hz\nowner: nobody\n")
    return SimpleNamespace(rig=rig, file=file, id="configs/joy/pad.yaml||joy_node.rate")


def test_a_file_that_no_rule_names_is_on_the_page_too(more):
    row = more.rig.page.rows()[more.id]
    assert (row.place, row.name) == ("More files / joy / pad", "joy_node.rate")
    assert (row.value, row.comment, row.kind, row.nodes) == (20.0, "Hz", PROGRAM, [])
    assert "configs/joy/pad.yaml||owner" in more.rig.page.rows()


def test_a_value_of_such_a_file_is_saved_and_counts_from_the_next_start(more):
    done = more.rig.page.restart([{"id": more.id, "value": 50.0}])
    assert "rate: 50.0  # Hz" in more.file.read_text()
    assert more.rig.pi.files["configs/joy/pad.yaml"] == more.file.read_text()
    assert more.rig.ended == []
    assert done[0]["result"] == APPLIED and "next start" in done[0]["reason"]


def test_a_file_that_is_a_list_shows_its_entries_by_number(more):
    more.file.write_text("- topic: a\n- topic: b\n")
    more.rig.page.restart([{"id": "configs/joy/pad.yaml||2.topic", "value": "c"}])
    assert more.file.read_text() == "- topic: a\n- topic: c\n"


def test_a_slow_rover_holds_back_its_own_values_alone(rig, monkeypatch):
    monkeypatch.setattr("params.param_page.PATIENCE", 0.05)
    answer, read = threading.Event(), rig.nodes.read
    rig.nodes.read = lambda node, names: answer.wait(5.0) and read(node, names)

    def running():
        return {r["name"]: r["running"] for r in rig.page.view()["rows"]}["steer.kp"]

    assert running() is None
    answer.set()
    monkeypatch.setattr("params.param_page.PATIENCE", 5.0)
    assert running() == 2.5


def test_every_parameter_file_is_on_the_page():
    page = ParamPage(REPO, None, FileValues(REPO, "real"), None, None, None)
    rows = page.rows().values()
    shown = {row.file for row in rows}
    files = {
        path.relative_to(REPO).as_posix()
        for place in PLACES
        for folder in REPO.glob(place)
        for path in folder.rglob("*.yaml")
        if "src/tests" not in path.as_posix()
    }
    assert files - shown == set()


def test_every_table_of_the_page_exists_and_knows_its_node():
    from params.param_page import Tables

    tables = Tables(yaml.safe_load(CONFIG.read_text())["tables"])
    assert all(tables.table(node) is not None for node in tables._classes)
    assert tables.kind("wheel_controller", "steer.kp") == LIVE
    assert tables.kind("wheel_controller", "remote") == PROGRAM
