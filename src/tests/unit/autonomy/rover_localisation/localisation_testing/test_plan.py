"""A choice made in the window becomes a list of runs, or says what is missing."""

from dataclasses import replace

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


def test_the_wheel_input_is_one_of_the_two_and_individual_wheels_by_default():
    assert Selection(("ekf",)).wheel_inputs == ("individual_wheels",)
    make_plan(Selection(("ekf",), quick=("clean",), wheel_inputs=("wheel_odometry",)))
    with pytest.raises(ValueError, match="wheel input"):
        make_plan(Selection(("ekf",), quick=("clean",), wheel_inputs=("both",)))
    with pytest.raises(ValueError, match="at least one wheel input"):
        make_plan(Selection(("ekf",), quick=("clean",), wheel_inputs=()))


def test_the_wheel_inputs_share_a_run_and_do_not_multiply_the_cases():
    both = ("individual_wheels", "wheel_odometry")
    one = Selection(("ekf",), ("flat",), ("wheels", "wheels_imu"), ("clean",), 2)
    cases = make_plan(replace(one, wheel_inputs=both))
    assert len(cases) == len(make_plan(one)) == 2 * (2 + 1)
    assert len({c.name for c in cases}) == len(cases)


def test_unity_has_its_own_scene_and_the_same_setups():
    cases = make_plan(
        Selection(("ekf",), ("mars_1",), ("wheels", "wheels_imu_gps"), simulator="unity")
    )
    assert [(c.world, c.setup, c.simulator) for c in cases] == [
        ("mars_1", "wheels", "unity"),
        ("mars_1", "wheels_imu_gps", "unity"),
    ]
    assert estimate_seconds(cases) > 100
    with pytest.raises(ValueError, match="unknown world: empty_world"):
        make_plan(Selection(("ekf",), ("empty_world",), ("wheels",), simulator="unity"))
    with pytest.raises(ValueError, match="unknown world: mars_1"):
        make_plan(Selection(("ekf",), ("mars_1",), ("wheels",)))
    with pytest.raises(ValueError, match="unknown simulator: carla"):
        make_plan(Selection(("ekf",), ("mars_1",), ("wheels",), simulator="carla"))
