"""Driving from the dashboard: the rover moves only while the page says so. No ROS."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "tools" / "pi"))
from up.drive_session import DriveSession, DriveTimes

pytestmark = pytest.mark.unit


class FakeTeleop:
    def __init__(self):
        self.mode, self.brake = "ackermann", False
        self.speed = type("Scale", (), {"value": 1.0})()
        self.idle = type("Gate", (), {"restarts": 0})()
        self.idle.restart = lambda: setattr(self.idle, "restarts", self.idle.restarts + 1)
        self.commands, self.stops, self.modes, self.ended = [], 0, [], False

    def command(self, held, boost):
        self.commands.append(("".join(sorted(held)), boost))

    def stop(self):
        self.stops += 1

    def request_mode(self, name):
        self.modes.append(name)

    def send_stop(self):
        self.ended = True


class Page:
    def __init__(self):
        self.now, self.nodes, self.dropped, self.joystick = 10.0, [], [], False
        self.session = DriveSession(
            self._make, self.dropped.append, lambda: self.joystick, DriveTimes(), lambda: self.now
        )

    def _make(self):
        self.nodes.append(FakeTeleop())
        return self.nodes[-1]

    def hold(self, *keys, stop=False):
        return self.session.hold(list(keys), False, 0.5, stop)

    def run(self, seconds):
        for _ in range(round(seconds / 0.02)):
            self.now += 0.02
            self.session.tick(self.now)


@pytest.fixture
def page():
    return Page()


def test_the_held_keys_reach_the_teleop_with_the_scale(page):
    assert page.hold("forward", "left") == {"mode": "ackermann", "brake": False}
    page.run(0.1)
    assert page.nodes[0].commands[-1] == ("aw", False) and page.nodes[0].speed.value == 0.5


def test_a_page_that_goes_silent_stops_the_rover_at_once(page):
    page.hold("forward")
    page.run(0.28)
    assert page.nodes[0].commands[-1][0] == "w" and page.nodes[0].stops == 0
    page.run(0.06)
    assert page.nodes[0].commands[-1][0] == "" and page.nodes[0].stops == 1


def test_a_stop_is_not_eased_and_a_release_is(page):
    page.hold("forward")
    page.hold()
    assert page.nodes[0].stops == 0
    page.hold("forward")
    page.hold(stop=True)
    assert page.nodes[0].stops == 1


def test_the_keys_and_the_joystick_never_drive_together(page):
    page.joystick = True
    with pytest.raises(ValueError, match="joystick"):
        page.hold("forward")
    page.joystick = False
    page.hold("forward")
    page.joystick = True  # it was started meanwhile
    page.run(0.04)
    assert page.nodes[0].commands[-1][0] == "" and page.nodes[0].stops == 1


def test_zeros_go_on_after_a_release_but_never_for_a_held_key(page):
    page.run(5)
    page.hold()
    node = page.nodes[0]
    for keys, zeros in (((), True), (("forward",), False)):
        node.brake, node.idle.restarts = True, 0
        page.hold(*keys)
        page.run(0.1)
        node.brake = False
        for _ in range(10):
            page.hold(*keys)
            page.run(0.06)
        assert (node.idle.restarts > 15) is zeros


def test_the_sender_goes_after_a_while_and_comes_back(page):
    page.hold()
    page.run(31)
    assert page.dropped == page.nodes and page.nodes[0].ended
    page.hold("forward")
    assert len(page.nodes) == 2


@pytest.mark.parametrize("keys", ["forward", ["up"], None])
def test_unknown_keys_are_refused(page, keys):
    with pytest.raises(ValueError):
        page.session.hold(keys, False, 0.5)


def test_leaving_stops_the_rover(page):
    page.hold("forward")
    page.session.shut()
    assert page.nodes[0].ended and page.dropped == page.nodes
