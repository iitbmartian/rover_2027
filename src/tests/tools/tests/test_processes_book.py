"""configs/stack/processes.yaml: the order of the processes, what they need, cycles."""

import pytest
import yaml
from processes_fakes import REPO, load_processes

from stack.processes import Launch, Process, Processes, ProcessesError, Timing

pytestmark = pytest.mark.unit

CHAIN = {
    "start_wait": 1,
    "stop_wait": 1,
    "poll": 1,
}


def book(tmp_path, processes):
    path = tmp_path / "processes.yaml"
    path.write_text(yaml.safe_dump({**CHAIN, "processes": processes}))
    return Processes.load(path)


def process(*needs):
    return {"needs": list(needs), "launch": [{"package": "p", "file": "f", "nodes": ["n"]}]}


def test_the_file_lists_every_process_of_the_plan():
    names = set(load_processes().names)
    assert names == {
        "can", "boards", "bench", "joints", "brake", "loops", "drive", "arm", "arm_joints",
        "teleop", "localization", "nav", "camera", "health", "sim",
    }  # fmt: skip


def test_a_process_starts_after_what_it_needs():
    assert load_processes().start_order(["boards"]) == ["can", "boards"]
    assert load_processes().start_order(["nav"]) == [
        "can", "boards", "joints", "brake", "loops", "drive", "localization", "nav",
    ]  # fmt: skip


def test_the_processes_of_a_command_are_started_once_each():
    order = load_processes().start_order(["drive", "arm", "teleop"])
    assert order == [
        "can", "boards", "joints", "arm_joints", "brake", "loops", "drive", "arm", "teleop",
    ]  # fmt: skip


def test_the_joystick_stands_beside_the_health_and_starts_alone():
    processes = load_processes()
    assert processes.start_order(["teleop"]) == ["teleop"]
    tree = dict(processes.tree())
    assert tree["teleop"] == tree["health"] == 0


def test_down_stops_the_process_named_only():
    processes = load_processes()
    assert processes.stop_order(["drive"]) == ["drive"]
    assert processes.stop_order(["boards", "drive"]) == ["drive", "boards"]


def test_a_simulator_stands_in_for_can_boards_and_joints():
    processes = load_processes()
    assert processes.start_order(["loops"], "gazebo") == ["brake", "sim", "loops"]
    assert processes.start_order(["arm"], "gazebo") == ["sim", "arm"]
    assert processes.needs_of("loops") == ("joints", "brake")


def test_the_bench_runs_on_the_boards_and_never_on_a_simulator():
    processes = load_processes()
    assert processes.start_order(["bench"]) == ["can", "boards", "bench"]
    assert "bench" not in processes.start_order(["drive", "bench"], "gazebo")


def test_an_unknown_process_is_refused_with_the_known_ones():
    with pytest.raises(ProcessesError, match="not a process; the processes are can"):
        load_processes().start_order(["engine"])


def test_an_unknown_need_is_refused(tmp_path):
    with pytest.raises(ProcessesError, match="a needs ghost, which is not a process"):
        book(tmp_path, {"a": process("ghost")})


def test_a_cycle_is_refused_and_shown(tmp_path):
    with pytest.raises(ProcessesError, match="in a circle: a -> c -> b -> a"):
        book(tmp_path, {"a": process("c"), "b": process("a"), "c": process("b")})


def test_a_missing_value_is_refused(tmp_path):
    path = tmp_path / "processes.yaml"
    path.write_text("processes: {}\n")
    with pytest.raises(ProcessesError):
        Processes.load(path)


def test_the_tree_puts_each_process_under_the_first_it_needs():
    rows = dict(load_processes().tree())
    assert rows["can"] == 0 and rows["boards"] == 1 and rows["joints"] == 2
    assert rows["loops"] == 3 and rows["drive"] == 4 and rows["brake"] == 0
    assert rows["camera"] == 0 and rows["nav"] == 6


def test_every_launch_file_of_the_processes_exists_in_the_repository():
    for name in load_processes().names:
        for launch in load_processes().get(name).launches:
            if launch.package == "zed_wrapper":
                continue  # not in this repository
            found = list((REPO / "src").glob(f"**/{launch.package}/launch/{launch.file}"))
            assert found, f"{name}: {launch.package} {launch.file}"


def test_the_nodes_chosen_by_an_argument_are_nodes_of_the_launch():
    for name in load_processes().names:
        for launch in load_processes().get(name).launches:
            assert set(launch.selects) <= set(launch.nodes), name


def test_a_node_with_two_owners_is_refused_and_also_is_not_an_owner():
    def process(name, launch):
        return Process(name, name, (), (launch,))

    timing = Timing(1, 1, 1)
    first = process("a", Launch("p", "a.launch.py", nodes=("brake",)))
    with pytest.raises(ProcessesError, match="brake belongs to a and to b"):
        Processes([first, process("b", Launch("p", "b.launch.py", nodes=("brake",)))], timing)
    Processes(
        [first, process("b", Launch("p", "b.launch.py", nodes=("c",), also=("brake",)))], timing
    )


def test_a_system_stands_for_its_processes_once_each():
    processes = load_processes()
    assert processes.members(["nav", "autonomy", "arm"]) == ["nav", "localization", "arm"]
    assert processes.members(["mobility"]) == ["drive"]
    assert processes.placed(lambda _: ("pi",)).systems == processes.systems


@pytest.mark.parametrize(
    ("systems", "words"),
    [
        ({"a": ["a"]}, "a is a process and a system"),
        ({"all": ["a", "ghost"]}, "the system all has ghost, which is not a process"),
        ({"all": []}, "the system all has no process"),
        (["a"], "of the wrong kind"),
    ],
)
def test_a_wrong_system_is_refused(tmp_path, systems, words):
    path = tmp_path / "processes.yaml"
    path.write_text(yaml.safe_dump({**CHAIN, "processes": {"a": process()}, "systems": systems}))
    with pytest.raises(ProcessesError, match=words):
        Processes.load(path)


def test_an_unknown_name_is_refused_with_the_systems_too():
    with pytest.raises(ProcessesError, match="the systems are mobility, cameras, autonomy"):
        load_processes().check_names(["engine"])
