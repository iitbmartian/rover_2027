"""The simulator comparison tests. The layer markers and the ROS_DOMAIN_ID of its own come from the
rover_test_utils plugin."""

from pathlib import Path

import pytest
from localisation_testing.scenarios import problems, table
from localisation_testing.sim_compare import run

RESULTS = Path(__file__).resolve().parents[5] / "test-results" / "localisation"
TABLES = []


@pytest.fixture
def compare():
    """Run one world with one setup and fail on what is wrong with it."""

    def check(world, setup):
        result = run(world, setup, RESULTS)
        TABLES.append(table(world, setup, result))
        assert problems(world, setup, result) == [], TABLES[-1]

    return check


def pytest_terminal_summary(terminalreporter):
    """The tables of all runs, which pytest would otherwise only show for a failed one."""
    for text in TABLES:
        terminalreporter.write_line("")
        terminalreporter.write_line(text)
