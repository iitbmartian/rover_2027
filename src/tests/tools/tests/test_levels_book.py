"""configs/stack/levels.yaml: the order of the levels, what they need, cycles."""

import pytest
import yaml
from levels_fakes import REPO, load_levels

from stack.levels import Levels, LevelsError

pytestmark = pytest.mark.unit

CHAIN = {
    "start_wait": 1,
    "stop_wait": 1,
    "poll": 1,
}


def book(tmp_path, levels):
    path = tmp_path / "levels.yaml"
    path.write_text(yaml.safe_dump({**CHAIN, "levels": levels}))
    return Levels.load(path)


def level(*needs):
    return {"needs": list(needs), "launch": [{"package": "p", "file": "f", "nodes": ["n"]}]}


def test_the_file_lists_every_level_of_the_plan():
    names = set(load_levels().names)
    assert names == {
        "can", "boards", "loops", "drive", "arm", "teleop", "localization", "nav", "camera",
        "health", "sim",
    }  # fmt: skip


def test_a_level_starts_after_what_it_needs():
    assert load_levels().start_order(["boards"]) == ["can", "boards"]
    assert load_levels().start_order(["nav"]) == [
        "can", "boards", "loops", "drive", "localization", "nav",
    ]  # fmt: skip


def test_the_levels_of_a_command_are_started_once_each():
    order = load_levels().start_order(["drive", "arm", "teleop"])
    assert order == ["can", "boards", "loops", "drive", "arm", "teleop"]


def test_down_stops_the_level_named_only():
    levels = load_levels()
    assert levels.stop_order(["drive"]) == ["drive"]
    assert levels.stop_order(["boards", "drive"]) == ["drive", "boards"]


def test_a_simulator_stands_in_for_can_and_boards():
    levels = load_levels()
    assert levels.start_order(["loops"], "gazebo") == ["sim", "loops"]
    assert levels.start_order(["arm"], "gazebo") == ["sim", "arm"]
    assert levels.needs_of("loops") == ("boards",)


def test_an_unknown_level_is_refused_with_the_known_ones():
    with pytest.raises(LevelsError, match="not a level; the levels are can"):
        load_levels().start_order(["engine"])


def test_an_unknown_need_is_refused(tmp_path):
    with pytest.raises(LevelsError, match="a needs ghost, which is not a level"):
        book(tmp_path, {"a": level("ghost")})


def test_a_cycle_is_refused_and_shown(tmp_path):
    with pytest.raises(LevelsError, match="in a circle: a -> c -> b -> a"):
        book(tmp_path, {"a": level("c"), "b": level("a"), "c": level("b")})


def test_a_missing_value_is_refused(tmp_path):
    path = tmp_path / "levels.yaml"
    path.write_text("levels: {}\n")
    with pytest.raises(LevelsError):
        Levels.load(path)


def test_the_tree_puts_each_level_under_the_first_it_needs():
    rows = dict(load_levels().tree())
    assert rows["can"] == 0 and rows["boards"] == 1 and rows["loops"] == 2 and rows["drive"] == 3
    assert rows["camera"] == 0 and rows["nav"] == 5


def test_every_launch_file_of_the_levels_exists_in_the_repository():
    for name in load_levels().names:
        for launch in load_levels().get(name).launches:
            if launch.package == "zed_wrapper":
                continue  # not in this repository
            found = list((REPO / "src").glob(f"**/{launch.package}/launch/{launch.file}"))
            assert found, f"{name}: {launch.package} {launch.file}"


def test_the_nodes_chosen_by_an_argument_are_nodes_of_the_launch():
    for name in load_levels().names:
        for launch in load_levels().get(name).launches:
            assert set(launch.selects) <= set(launch.nodes), name
