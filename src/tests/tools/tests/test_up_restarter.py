"""Restarting nodes: seen to go, seen to come back, and said when they do not. No ROS."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "tools" / "pi"))
from up.pi_link import PiLink
from up.restarter import Restarter

pytestmark = pytest.mark.unit


class Stack:
    def __init__(self, up, back=True):
        self.up, self.back, self.now, self.ended, self.dropped = set(up), back, 0.0, [], 0
        self.returns, self.bridges = [], 0
        self.joystick = self
        self.running = False

    def names(self):
        for name, at in list(self.returns):
            if self.now >= at:
                self.up.add(name)
        return self.up

    def end(self, nodes):
        self.ended.append(nodes)
        self.up -= set(nodes)
        if self.back:
            self.returns += [(n, self.now + 2.0) for n in nodes]

    def restarter(self):
        def sleep(seconds):
            self.now += seconds

        def drop():
            self.dropped += 1

        def refresh():
            self.bridges += 1

        return Restarter(self.names, self.end, self, drop, refresh, sleep, lambda: self.now)


def test_only_what_runs_is_restarted_and_awaited():
    stack = Stack({"swerve_kinematics", "brake"})
    assert stack.restarter()(["swerve_kinematics", "wheel_odometry"]) == ""
    assert stack.ended == [["swerve_kinematics"]] and stack.now >= 2.0
    assert stack.bridges == 1


def test_a_node_that_stays_away_is_named():
    stack = Stack({"arm_mode"}, back=False)
    assert "did not come back: arm_mode" in stack.restarter()(["arm_mode"])


def test_the_keys_of_the_page_and_a_window_are_no_programs_of_the_stack():
    stack = Stack({"teleop_dashboard", "teleop_rover_gui"})
    assert "keyboard window" in stack.restarter()(["teleop_dashboard", "teleop_rover_gui"])
    assert stack.dropped == 1 and stack.ended == []


def test_the_name_of_a_node_cannot_carry_a_command():
    with pytest.raises(ValueError):
        PiLink("pi@x", {}).restart_nodes(["a; reboot"])
