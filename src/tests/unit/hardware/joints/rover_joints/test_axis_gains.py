"""The gains reach an axis after a change and at every start, and are sent once each time."""

from dataclasses import replace

import pytest
from arm_bench import JointBench
from rover_joints.arm.arm_joint import JointCommand
from rover_joints.arm.odrive.axis_gains import AxisGains, GainSender

pytestmark = pytest.mark.unit

GAINS = AxisGains(20.0, 0.15, 0.5, 10.0, 6.0)


def test_the_same_gains_again_are_not_sent():
    sender = GainSender(GAINS)
    assert sender.take() is GAINS
    sender.change(replace(GAINS))
    assert sender.take() is None


def test_a_change_before_the_first_take_sends_only_the_newest():
    sender = GainSender(GAINS)
    newer = replace(GAINS, pos_gain=25.0)
    sender.change(newer)
    assert (sender.take(), sender.take()) == (newer, None)


def test_a_change_while_the_joint_moves_reaches_the_axis_without_a_stop():
    bench = JointBench()
    bench.run(0.1, JointCommand(0.0))
    bench.run(1.0, JointCommand(0.1))
    assert bench.joint.mode == "velocity"
    bench.joint.axis.gains.change(replace(bench.joint.axis.gains.gains, vel_gain=0.2))
    before = len(bench.sent)
    bench.run(0.1, JointCommand(0.1))
    assert bench.drive.gains["vel_gain"] == 0.2
    assert [c.gains is not None for c in bench.sent[before:]].count(True) == 1
    assert bench.joint.mode == "velocity" and bench.drive.turn_rate > 0.0


def test_an_odrive_that_restarted_gets_its_gains_again():
    bench = JointBench()
    bench.run(0.5)
    assert bench.drive.gains["pos_gain"] == 20.0
    bench.silent = True
    bench.drive.restart()
    bench.run(0.8)
    assert bench.drive.gains == {}
    bench.silent = False
    bench.run(0.3)
    assert bench.drive.gains == {
        "pos_gain": 20.0,
        "vel_gain": pytest.approx(1 / 6),
        "vel_integrator_gain": pytest.approx(1 / 3),
        "velocity_limit": 10.0,
        "current_limit": 6.0,
    }
