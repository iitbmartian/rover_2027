"""StatusText: the rows as lines, limited to boards or a bus, with the overall row always kept."""

import pytest
from rover_can_supervisor.status.can_summary import CanSummary
from rover_can_supervisor.status.status_text import StatusText
from supervisor_readings import bus

pytestmark = pytest.mark.unit

PREFIX = "can_supervisor"


@pytest.fixture
def rows():
    buses = [bus("can0", ["fr", "fl"]), bus("can1", ["wrist"])]
    return CanSummary(PREFIX).rows(buses, None, "")


def names(lines):
    """The row names of the lines: 'ok     board fr: healthy' gives 'board fr'."""
    return [line.split(": ", 1)[0].split(maxsplit=1)[1] for line in lines]


def test_every_row_is_a_line_with_its_level_first(rows):
    lines = StatusText.lines(rows, PREFIX)
    assert names(lines) == [
        "bus can0",
        "board fr",
        "board fl",
        "bus can1",
        "board wrist",
        "system",
        "overall",
    ]
    assert lines[0].startswith("ok     bus can0: ")


def test_named_boards_give_their_rows_and_the_overall_row_only(rows):
    lines = StatusText.lines(rows, PREFIX, {"fr", "wrist"})
    assert names(lines) == ["board fr", "board wrist", "overall"]


def test_a_bus_gives_its_bus_row_its_boards_and_the_overall_row(rows):
    lines = StatusText.lines(rows, PREFIX, set(), "can1")
    assert names(lines) == ["bus can1", "board wrist", "overall"]
