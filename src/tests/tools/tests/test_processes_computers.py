"""configs/stack/computers.yaml: where each process runs, and which computer this is."""

import pytest
from processes_fakes import REPO, load_processes

from stack.computers import Computers, ComputersError

pytestmark = pytest.mark.unit


@pytest.fixture
def computers():
    return Computers.load(REPO / "configs/stack/computers.yaml")


def test_the_file_places_the_processes_as_planned(computers):
    assert computers.runs("boards") == ("pi",)
    assert computers.runs("camera") == ("jetson",)
    assert computers.runs("nav") == ("nuc",)
    assert computers.runs("teleop") == ("laptop",)
    assert computers.runs("health") == ("pi", "jetson", "nuc")
    assert computers.domain == 10


def test_every_process_has_a_computer_but_the_simulator(computers):
    for name in load_processes().names:
        assert computers.runs(name) or name == "sim", name


def test_nav_from_the_laptop_is_one_step_per_computer_in_order(computers):
    order = load_processes().start_order(["nav"])
    steps = computers.steps(order, "laptop")
    assert [(s.computer, s.processes) for s in steps] == [
        ("pi", ("can", "boards", "joints")),
        ("nuc", ("brake", "loops", "drive", "localization", "nav")),
    ]


def test_a_simulator_puts_every_process_on_this_computer(computers):
    order = load_processes().start_order(["nav"], "gazebo")
    steps = computers.steps(order, "laptop", "gazebo")
    assert [s.computer for s in steps] == ["laptop"]
    assert "sim" in steps[0].processes and "boards" not in steps[0].processes
    assert computers.domain_for("gazebo") == 42


def test_a_process_that_two_computers_run_is_a_step_for_each(computers):
    assert [s.computer for s in computers.steps(["health"], "laptop")] == ["pi", "jetson", "nuc"]


def test_this_computer_comes_from_the_option_then_the_variable_then_the_host(computers):
    assert computers.this("nuc", {"ROVER_COMPUTER": "pi"}, "x") == "nuc"
    assert computers.this("", {"ROVER_COMPUTER": "pi"}, "x") == "pi"
    assert computers.this("", {}, "Jetson") == "jetson"


def test_an_unnamed_computer_is_refused_with_the_fix(computers):
    with pytest.raises(ComputersError, match="--computer <name> or set ROVER_COMPUTER"):
        computers.this("", {}, "somebody")
    with pytest.raises(ComputersError, match="not a computer"):
        computers.this("toaster", {}, "x")


def test_a_process_no_computer_runs_is_refused():
    only = Computers.load(REPO / "configs/stack/computers.yaml")
    with pytest.raises(ComputersError, match="no computer runs ghost"):
        only.steps(["ghost"], "pi")
