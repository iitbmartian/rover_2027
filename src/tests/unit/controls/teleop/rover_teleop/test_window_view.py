"""The words on the brake button of the teleop window. No display needed."""

import pytest
from rover_teleop.keyboard.window_view import WindowView

pytestmark = pytest.mark.unit


def test_the_button_says_brake_while_driving_is_allowed():
    assert WindowView.brake_label(engaged=False)[0] == "BRAKE"


def test_the_button_says_release_while_the_brake_is_on():
    assert WindowView.brake_label(engaged=True)[0] == "RELEASE"


@pytest.mark.parametrize("engaged", [False, True])
def test_a_request_that_was_not_taken_is_shown_whatever_the_state(engaged):
    assert WindowView.brake_label(engaged, unsent=True)[0] == "STOP NOT SENT"
