"""expectations.yaml is read in full: a missing or an unknown value is an error."""

import copy

import pytest

pytest.importorskip("rclpy")
from rover_test_utils.system.expectations import Expectations  # noqa: E402
from rover_test_utils.system.stack import LaunchedStack  # noqa: E402
from system_data import DATA  # noqa: E402

pytestmark = pytest.mark.unit


def test_a_complete_file_loads():
    found = Expectations.from_dict(DATA)
    assert [n.name for n in found.nodes] == ["talker", "hearer"]
    assert found.topics[0].publishers == {"talker": ["reliable, volatile"]}


@pytest.mark.parametrize("key", sorted(DATA))
def test_a_missing_section_is_an_error(key):
    data = copy.deepcopy(DATA)
    del data[key]
    with pytest.raises(ValueError, match=key):
        Expectations.from_dict(data)


def test_a_missing_value_inside_an_entry_is_an_error():
    data = copy.deepcopy(DATA)
    del data["nodes"][0]["lifecycle"]
    with pytest.raises(ValueError, match="lifecycle"):
        Expectations.from_dict(data)


def test_an_unknown_value_is_an_error():
    data = copy.deepcopy(DATA)
    data["timeouts"]["spare"] = 1
    with pytest.raises(ValueError, match="spare"):
        Expectations.from_dict(data)


def test_a_missing_stop_setting_is_an_error():
    with pytest.raises(KeyError):
        Expectations.from_dict(DATA).stop["speed"]


ALSO = {"package": "demo", "file": "more.launch.py", "arguments": {"x": 1}}


def test_a_launch_has_no_other_launch_files_unless_it_names_them():
    assert Expectations.from_dict(DATA).launch.also == ()


def test_a_launch_may_name_launch_files_started_beside_it():
    data = copy.deepcopy(DATA)
    data["launch"]["also"] = [ALSO]
    found = Expectations.from_dict(data).launch
    assert [(launch.file, launch.arguments) for launch in found.also] == [
        ("more.launch.py", {"x": 1})
    ]


def test_a_stack_starts_every_launch_file_with_its_own_arguments():
    data = copy.deepcopy(DATA)
    data["launch"]["also"] = [ALSO]
    stack = LaunchedStack(Expectations.from_dict(data).launch, {"channel": "vcan0"})
    assert stack.commands == [
        ["ros2", "launch", "demo", "demo.launch.py", "channel:=vcan0"],
        ["ros2", "launch", "demo", "more.launch.py", "x:=1"],
    ]
