"""configs/stack/computers.yaml: where each process runs, and which computer this is."""

import pytest
from processes_fakes import REPO, load_processes, split_computers

from stack.computers import Computers, ComputersError

pytestmark = pytest.mark.unit


@pytest.fixture
def computers():
    return Computers.load(REPO / "configs/stack/computers.yaml")


def test_the_file_places_the_processes_as_planned(computers):
    for process in ("can", "boards", "loops", "drive", "arm", "localization", "nav", "health"):
        assert computers.runs(process) == ("pi",), process
    assert computers.runs("teleop") == ("laptop",)
    assert computers.domain == 10


def test_every_process_has_a_computer_but_the_simulator_and_the_camera(computers):
    nowhere = [name for name in load_processes().names if not computers.runs(name)]
    assert sorted(nowhere) == ["camera", "sim"]  # the ZED 2i needs the Jetson


def test_the_file_in_git_holds_no_address(computers):
    assert all(not computers.get(name).target for name in computers.names)


def test_nav_from_the_laptop_is_one_step_per_computer_in_order():
    order = load_processes().start_order(["nav"])
    steps = split_computers().steps(order, "laptop")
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


def test_a_process_that_two_computers_run_is_a_step_for_each():
    assert [s.computer for s in split_computers().steps(["health"], "laptop")] == [
        "pi",
        "jetson",
        "nuc",
    ]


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


@pytest.fixture
def own(tmp_path):
    """Computers with a file of this person's own, outside git."""

    def load(text):
        path = tmp_path / "computers.yaml"
        path.write_text(text, encoding="utf-8")
        return Computers.load(REPO / "configs/stack/computers.yaml", path)

    return load


def test_the_own_file_adds_the_address_the_checkout_and_which_computer_this_is(own):
    computers = own("this: laptop\ncomputers: {pi: {address: 10.0.0.2, user: me, checkout: ~/r}}")
    assert computers.get("pi").target == "me@10.0.0.2"
    assert computers.checkout_on("pi") == "~/r"
    assert computers.checkout_on("nuc") == computers.checkout
    assert computers.this("", {}, "somebody") == "laptop"
    assert computers.this("", {"ROVER_COMPUTER": "pi"}, "somebody") == "pi"
    assert computers.runs("drive") == ("pi",)


@pytest.mark.parametrize(
    ("text", "words"),
    [
        ("computers: {py: {address: a}}", "py is not a computer"),
        ("computers: {pi: {adress: a}}", "adress"),
        ("computers: {pi: {address: -oProxyCommand=x}}", "address"),
        ("this: toaster", "toaster is not a computer"),
        ("computers: [pi]", "wrong kind"),
        ("{", "cannot be read"),
    ],
)
def test_a_wrong_own_file_is_refused_with_the_reason(own, text, words):
    with pytest.raises(ComputersError, match=words):
        own(text)


def test_a_computer_without_an_address_is_refused_with_where_to_put_it(own):
    with pytest.raises(ComputersError, match="pi has no address.*computers.yaml"):
        own("this: laptop").reach("pi")


def test_every_process_is_on_a_computer_that_has_what_it_uses(computers):
    processes = load_processes()
    for process in map(processes.get, processes.names):
        for place in computers.runs(process.name):
            computers.check_provides(place, process)


def test_a_process_is_refused_where_something_it_uses_is_missing(computers):
    camera = load_processes().get("camera")
    with pytest.raises(ComputersError, match=r"camera uses gpu, zed, which pi .*\(jetson does\)"):
        computers.check_provides("pi", camera)
    computers.check_provides("jetson", camera)
    computers.check_provides("somebody", camera)  # a computer the file does not know
