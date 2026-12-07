"""expectations.yaml is read in full: a missing or an unknown value is an error."""

import copy

import pytest

pytest.importorskip("rclpy")
from rover_test_utils.system.expectations import Expectations  # noqa: E402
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
