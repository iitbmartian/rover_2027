"""A choice made in the window becomes a list of runs, or says what is missing."""

import pytest
from localisation_testing.plan import QUICK, Selection, estimate_seconds, make_plan

pytestmark = pytest.mark.unit


def test_every_world_is_run_with_every_setup_and_repeat():
    cases = make_plan(
        Selection(("ekf",), ("empty_world", "bars"), ("wheels", "wheels_imu"), ("clean",), 3)
    )
    assert len(cases) == 3 * (2 * 2 + 1)
    assert len({c.name for c in cases}) == len(cases)
    assert [c.repeat for c in cases] == sorted(c.repeat for c in cases)
    assert cases[0].kind == "quick" and cases[0].world == "quick"


def test_a_quick_test_needs_no_world():
    cases = make_plan(Selection(("ekf", "ukf"), quick=QUICK))
    assert [c.setup for c in cases] == ["bias", "clean", "noisy"]
    assert estimate_seconds(cases) > 100


@pytest.mark.parametrize(
    "selection,text",
    [
        (Selection((), quick=("clean",)), "algorithm"),
        (Selection(("ekf",)), "choose worlds"),
        (Selection(("ekf",), worlds=("flat",)), "sensor setup"),
        (Selection(("ekf",), setups=("wheels",)), "world"),
        (Selection(("ekf",), quick=("clean",), repeats=0), "repeats"),
        (Selection(("ekf",), quick=("clean",), repeats=51), "repeats"),
        (Selection(("kalman",), quick=("clean",)), "unknown algorithm: kalman"),
        (Selection(("ekf",), ("moon",), ("wheels",)), "unknown world: moon"),
    ],
)
def test_what_cannot_be_run_says_why(selection, text):
    with pytest.raises(ValueError, match=text):
        make_plan(selection)
