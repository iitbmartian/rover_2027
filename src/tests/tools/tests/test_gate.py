import gate
import pytest

pytestmark = pytest.mark.unit


def judge(
    scope="success",
    lint="success",
    unit="success",
    ros2="success",
    firmware="success",
    packages="all",
    chips="stm32",
):
    stages = {"scope": scope, "lint": lint, "unit": unit, "ros2": ros2, "firmware": firmware}
    return gate.problems(stages, packages, chips)


def test_every_stage_passed():
    assert judge() == []


def test_stages_may_be_skipped_when_nothing_was_selected():
    skipped = {"unit": "skipped", "ros2": "skipped", "firmware": "skipped"}
    assert judge(**skipped, packages="", chips="") == []


@pytest.mark.parametrize(
    "case",
    [
        {"unit": "failure"},
        {"ros2": "cancelled"},
        {"unit": "skipped"},
        {"lint": "failure", "unit": "skipped", "ros2": "skipped", "packages": ""},
        {
            "scope": "failure",
            "lint": "skipped",
            "unit": "skipped",
            "ros2": "skipped",
            "packages": "",
        },
        {"lint": "skipped", "packages": ""},
        {"firmware": "skipped"},
        {"firmware": "failure", "chips": ""},
    ],
)
def test_anything_else_fails(case):
    assert judge(**case)


@pytest.mark.parametrize(
    "boards,exist,expected",
    [("all", [], "no boards yet"), ("", ["lamp"], "no board selected"), ("lamp", ["lamp"], "lamp")],
)
def test_what_the_firmware_stage_covered_is_said(boards, exist, expected):
    assert expected in gate.coverage_of_boards(boards, exist)
