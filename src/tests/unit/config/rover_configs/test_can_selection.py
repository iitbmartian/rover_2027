"""CanSelection: which buses can.launch.py starts, on which interface, with which boards running."""

import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[5]
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))

from rover_configs import CanSelection, ConfigLoader, LaunchFiles  # noqa: E402

pytestmark = pytest.mark.unit


@pytest.fixture(scope="module")
def files(tmp_path_factory):
    return LaunchFiles(ConfigLoader(REPO / "configs").load(), tmp_path_factory.mktemp("ros"))


def select(files, buses="", channel="", boards=""):
    return CanSelection(files, buses, channel, boards)


def names(selection):
    return [b.name for b in selection.buses]


def test_every_bus_with_boards_by_default(files):
    selection = select(files)
    assert names(selection) == ["can0", "can1"]
    assert selection.channel("can0") == ""
    assert selection.boards("can0") == []


@pytest.mark.parametrize("text", ["can1", " can1 ", "can1,"])
def test_one_bus_by_name(files, text):
    assert names(select(files, buses=text)) == ["can1"]


def test_a_comma_list_keeps_the_order_of_the_file(files):
    assert names(select(files, buses="can1,can0")) == ["can0", "can1"]


def test_an_unknown_bus_is_refused_with_the_known_ones(files):
    with pytest.raises(ValueError, match="no boards on bus can9"):
        select(files, buses="can9")


def test_one_channel_is_the_interface_of_the_one_bus(files):
    selection = select(files, buses="can0", channel="vcan0")
    assert selection.channel("can0") == "vcan0"


def test_one_channel_for_two_buses_is_refused_and_the_pair_form_named(files):
    with pytest.raises(ValueError, match="can0=vcan0,can1=vcan0"):
        select(files, channel="vcan0")


def test_pairs_set_the_interface_of_each_bus(files):
    selection = select(files, channel="can0=vcan0, can1=vcan1")
    assert [selection.channel(b) for b in ("can0", "can1")] == ["vcan0", "vcan1"]


def test_a_pair_for_a_bus_that_is_left_out_is_ignored(files):
    selection = select(files, buses="can0", channel="can0=vcan0,can1=vcan0")
    assert names(selection) == ["can0"]
    assert selection.channel("can1") == ""


def test_a_pair_for_a_bus_that_does_not_exist_is_refused(files):
    with pytest.raises(ValueError, match="channel names bus can9"):
        select(files, channel="can9=vcan0")


def test_a_pair_that_is_no_pair_is_refused(files):
    with pytest.raises(ValueError, match="bus=interface"):
        select(files, channel="can0=vcan0,vcan1")


def test_boards_pick_the_buses_that_carry_them(files):
    selection = select(files, boards="fr,fl")
    assert names(selection) == ["can0"]
    assert selection.boards("can0") == ["fr", "fl"]


def test_boards_on_both_buses_are_split_by_bus(files):
    selection = select(files, boards="fr, wrist")
    assert names(selection) == ["can0", "can1"]
    assert selection.boards("can0") == ["fr"]
    assert selection.boards("can1") == ["wrist"]


def test_an_unknown_board_is_refused(files):
    with pytest.raises(ValueError, match="no board nowhere"):
        select(files, boards="nowhere")


def test_a_board_on_a_bus_that_is_not_started_is_refused(files):
    with pytest.raises(ValueError, match="wrist is on can1"):
        select(files, buses="can0", boards="wrist")
