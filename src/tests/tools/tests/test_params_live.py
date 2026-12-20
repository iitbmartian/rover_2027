"""rover params: what a save sends, what it leaves alone, and how it is undone. No ROS."""

import sys
from pathlib import Path

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "tools"))
from params.file_values import NODES, FilesError, FileValue, FileValues
from params.file_watch import FileWatch
from params.live_params import ABSENT, APPLIED, NOTE, REFUSED, Answer, LiveParams
from params.yaml_edit import EditError, YamlEdit

pytestmark = pytest.mark.unit
REPO = Path(__file__).resolve().parents[4]
FILE = "configs/loops.yaml"


class Files:
    """Each line `name: number` of the file is a parameter of the node `loops`."""

    def __init__(self, repo):
        self.repo = repo

    def read(self):
        out = {}
        for line in (self.repo / FILE).read_text().splitlines():
            name, _, value = line.partition(": ")
            try:
                out[name] = FileValue(float(value), FILE)
            except ValueError:
                raise FilesError("not valid YAML") from None
        return {"loops": out}


class Nodes:
    def __init__(self):
        self.has, self.sent, self.up = {"kp": 1.0, "ki": 2.0}, [], True

    def send(self, node, values):
        self.sent.append(values)
        if not self.up:
            return dict.fromkeys(values, Answer(ABSENT))
        out = {}
        for name, value in values.items():
            out[name] = Answer(REFUSED, "negative") if value < 0 else Answer(APPLIED)
            if value >= 0:
                self.has[name] = value
        return out

    def read(self, node, names):
        return {n: self.has[n] for n in names if n in self.has} if self.up else None


class Rig:
    def __init__(self, repo):
        self.repo, self.nodes, self.pi = repo, Nodes(), "kp: 1.0\nki: 2.0\n"
        (repo / "configs").mkdir()
        (repo / FILE).write_text(self.pi)
        self.live = LiveParams(repo, Files(repo), FileWatch(repo), self.nodes, self._keep)

    def _keep(self, path, before, after):
        if self.pi != before:
            return "not copied: the Pi's file differs"
        self.pi = after
        return ""

    def save(self, text):
        (self.repo / FILE).write_text(text)
        return [(c.name, c.result) for c in self.live.look()]


@pytest.fixture
def rig(tmp_path):
    return Rig(tmp_path)


def test_only_the_changed_value_is_sent_and_the_file_is_kept(rig):
    assert rig.save("kp: 3.0\nki: 2.0\n") == [("kp", APPLIED)]
    assert rig.nodes.sent == [{"kp": 3.0}] and rig.pi.startswith("kp: 3.0")
    assert rig.live.look() == []


def test_a_refused_value_is_not_copied_and_the_next_good_save_is(rig):
    assert rig.save("kp: -3.0\nki: 2.0\n")[0] == ("kp", REFUSED)
    assert rig.pi.startswith("kp: 1.0") and rig.nodes.has["kp"] == 1.0
    assert rig.save("kp: 3.5\nki: 2.0\n") == [("kp", APPLIED)]
    assert rig.pi.startswith("kp: 3.5")


def test_a_broken_file_sends_nothing_and_the_repair_sends_all_that_differs(rig):
    assert rig.save("kp: [\nki: 5.0\n") == [("", REFUSED)]
    assert rig.nodes.sent == [] and rig.live.view()["problem"]
    assert rig.save("kp: 4.0\nki: 5.0\n") == [("kp", APPLIED), ("ki", APPLIED)]
    assert rig.live.view()["problem"] == ""


def test_undo_puts_the_old_text_and_value_back(rig):
    rig.save("kp: 3.0\nki: 2.0\n")
    rig.live.undo(1)
    assert rig.nodes.has["kp"] == 1.0 and rig.pi == "kp: 1.0\nki: 2.0\n"


def test_a_partly_refused_save_can_be_undone_too(rig):
    rig.save("kp: -3.0\nki: 7.0\n")
    assert rig.nodes.has == {"kp": 1.0, "ki": 7.0} and rig.live.view()["undoable"] == [1]
    rig.live.undo(1)
    assert rig.nodes.has == {"kp": 1.0, "ki": 2.0}


def test_undo_never_drops_a_newer_text(rig):
    rig.save("kp: 3.0\nki: 2.0\n")
    rig.save("kp: 3.0\nki: 7.0\n")
    with pytest.raises(ValueError, match="changed again"):
        rig.live.undo(1)


def test_a_pi_with_another_file_is_left_alone_and_said(rig):
    rig.pi = "kp: 9.0\n"
    assert rig.save("kp: 3.0\nki: 2.0\n") == [("kp", APPLIED), ("", NOTE)]
    assert rig.pi == "kp: 9.0\n"


def test_differences_compares_with_the_running_node(rig):
    rig.nodes.has["ki"] = 8.0
    assert [(c.name, c.old, c.new) for c in rig.live.differences()] == [("ki", "8.0", "2.0")]
    rig.live.apply_all()
    assert rig.nodes.has["ki"] == 2.0


def test_files_compiled_into_the_boards_are_never_live():
    assert "flash" in FileValues.not_live("configs/can/boards.yaml")
    assert FileValues.not_live("configs/mobility/nodes/loops.yaml") == ""


TEXT = """# tuned on the bench
/**:
  ros__parameters:
    top: 0.6   # m/s
loops:
  ros__parameters:
    steer: {kp: 2.5, ki: 0.8}  # with the new motors
    on: false
    list:
      - 1
"""


@pytest.mark.parametrize(
    "name,value,line",
    [
        ("steer.kp", 3.0, "    steer: {kp: 3.0, ki: 0.8}  # with the new motors"),
        ("steer.ki", 1e-05, "    steer: {kp: 2.5, ki: 1.0e-05}  # with the new motors"),
        ("top", 0.5, "    top: 0.5   # m/s"),
        ("on", True, "    on: true"),
    ],
)
def test_a_saved_value_changes_its_place_and_nothing_else(name, value, line):
    before, after = TEXT.splitlines(), YamlEdit.replace(TEXT, "loops", name, value).splitlines()
    assert [b for a, b in zip(before, after, strict=True) if a != b] == [line]


@pytest.mark.parametrize("name", ["steer.kd", "list"])
def test_what_cannot_be_written_safely_is_refused(name):
    with pytest.raises(EditError):
        YamlEdit.replace(TEXT, "loops", name, [2])


def test_the_files_of_the_other_nodes_are_those_of_their_packages():
    from rover_arm_control.settings import NODE_FILES as ARM

    health = (REPO / "src/hardware/rover_health/rover_health/settings.py").read_text()
    start = health.index("NODE_FILES = {") + len("NODE_FILES = ")
    wanted = {
        **ARM,
        **yaml.safe_load(
            health[start : health.index("\n}", start) + 2].replace("(", "[").replace(")", "]")
        ),
    }
    launch = (REPO / "src/hardware/joints/rover_joints/launch/arm_joints.launch.py").read_text()
    given = yaml.safe_load(NODES.read_text())["more_nodes"]
    arm_joints = given.pop("arm_joints")
    assert arm_joints and all(file.removeprefix("configs/") in launch for file in arm_joints)
    assert given == {n: [f"configs/{f}" for f in files] for n, files in wanted.items() if files}
