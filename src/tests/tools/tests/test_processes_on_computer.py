"""rover up nav on:laptop: the place for one start, and how down, restart and logs find it again."""

import pytest
from processes_fakes import Rig, load_processes, split_computers

from stack.session import Session

pytestmark = pytest.mark.unit


class FakeRemote:
    """Other computers: what each says it started, and the commands it was sent."""

    def __init__(self, started=None):
        self.answers = started or {}
        self.sent, self.asked = [], []

    def started(self, computer):
        self.asked.append(computer)
        return self.answers.get(computer, [])

    def run(self, computer, action, processes, flags=()):
        self.sent.append((computer, action, tuple(processes)))
        return 0


@pytest.fixture
def laptop(tmp_path):
    """(session, rig, remote) of a laptop; nav runs on the nuc by its computers.yaml."""

    def make(started=None):
        rig, remote = Rig(tmp_path, computer="laptop"), FakeRemote(started)
        session = Session(
            load_processes(),
            split_computers(),
            "laptop",
            "",
            rig.runner,
            remote,
            rig.parts.graph,
            rig.out,
        )
        return session, rig, remote

    return make


def test_only_the_process_named_moves(laptop):
    session, rig, remote = laptop()
    assert session.up(["nav"], on="laptop") == 0
    assert remote.sent == [
        ("pi", "up", ("can", "boards", "joints")),
        ("nuc", "up", ("brake", "loops", "drive", "localization")),
    ]
    assert [words[2] for words in rig.world.started] == ["rover_nav2"]
    assert next(r.computer for r in session.rows() if r.name == "nav") == "laptop"


def test_down_stops_it_where_it_runs_and_asks_nobody_else_for_it(laptop):
    session, rig, remote = laptop()
    session.up(["nav"], on="laptop")
    remote.sent.clear()
    assert session.down(["nav"], alone=True) == 0
    assert not rig.world.pids and not remote.sent and not remote.asked


def test_down_finds_a_process_on_another_computer(laptop):
    session, _, remote = laptop({"pi": ["nav"]})
    assert session.down(["nav"], alone=True) == 0
    assert remote.sent == [("pi", "down", ("nav",))]


def test_down_without_a_name_stops_what_on_moved_too(laptop):
    session, rig, remote = laptop({"pi": ["camera", "can"]})
    session.up(["nav"], on="laptop")
    remote.answers["jetson"] = []
    remote.sent.clear()
    assert session.down([]) == 0
    stopped = {(computer, p) for computer, _, names in remote.sent for p in names}
    assert not rig.world.pids and ("nuc", "nav") not in stopped
    assert ("pi", "camera") in stopped and ("jetson", "camera") not in stopped


def test_down_goes_on_when_a_computer_does_not_answer(laptop):
    session, rig, remote = laptop({"pi": None})
    assert session.down(["nav"], alone=True) == 0
    assert remote.sent == [("nuc", "down", ("nav",))]
    assert any("pi does not say" in line for line in rig.out.lines)


def test_restart_starts_it_again_where_it_ran(laptop):
    session, rig, _ = laptop()
    session.up(["nav"], on="laptop")
    assert session.restart(["nav"]) == 0
    assert [words[2] for words in rig.world.started] == ["rover_nav2"] * 2


def test_logs_are_read_where_it_runs(laptop):
    session, _, remote = laptop({"pi": ["nav"]})
    session.logs_elsewhere("nav", False, False)
    assert remote.sent == [("pi", "logs", ("nav",))]
    session.up(["bench"], on="laptop")
    assert session.logs_elsewhere("bench", False, False) is None


def test_a_process_that_runs_elsewhere_is_refused_and_nothing_starts(laptop):
    session, rig, remote = laptop()
    rig.world.nodes += ["bt_navigator"]  # a part of it is enough
    assert session.up(["nav"], on="laptop") == 1
    assert "nav already runs and was not started on laptop" in rig.out.errors[0][0]
    assert not rig.world.started and not remote.sent


def test_a_second_start_on_the_same_computer_is_skipped(laptop):
    session, rig, _ = laptop()
    session.up(["nav"], on="laptop")
    assert session.up(["nav"], on="laptop") == 0
    assert len(rig.world.started) == 1


def test_health_runs_at_home_and_on_the_other_computer(laptop):
    session, rig, remote = laptop()
    assert session.up(["health"], on="laptop") == 0
    assert any("computer:=laptop" in words for words in rig.world.started)
    session.down(["health"])
    assert {computer for computer, _, _ in remote.sent} == {"pi", "jetson", "nuc"}
    assert not rig.world.pids


def test_the_computer_must_exist_and_have_what_the_process_uses(laptop):
    session, rig, remote = laptop()
    assert session.up(["nav"], on="toaster") == 1
    assert "toaster is not a computer" in rig.out.errors[0][0] and not remote.sent


def test_a_simulator_on_this_laptop_is_not_the_rover(laptop, tmp_path):
    session, _, remote = laptop()
    simulated = Rig(tmp_path, "gazebo", computer="laptop")  # the same ~/.rover
    assert simulated.runner.up(["sim", "loops", "drive"]) == 0
    assert simulated.runner.started(["drive"]) == ["drive"]
    assert session.down(["drive"], alone=True) == 0
    assert remote.sent == [("nuc", "down", ("drive",))] and simulated.world.pids


def test_down_here_also_stops_a_process_without_a_computer_of_its_own(laptop):
    session, rig, _ = laptop()
    session._computers.runs = lambda _: ()  # as the camera in computers.yaml
    rig.runner.up(["nav"])
    assert session.down([], here=True) == 0
    assert not rig.world.pids
