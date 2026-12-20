"""A wheel counts only while its board reports ready in a fresh health report."""

import pytest
from rover_joints.common.board_gate import BoardGate
from rover_msgs.msg import BoardHeartbeat

pytestmark = pytest.mark.unit


def report(board, ready=True, flags=(), restarted=0):
    return BoardHeartbeat(board=board, ready=ready, flags=list(flags), restarted=restarted)


def test_closed_until_a_report_names_the_wheel_ready():
    gate = BoardGate(required=True, timeout=2.0)
    assert not gate.open("fl", 0.0)
    gate.take(report("fl"), 1.0)
    gate.take(report("fr", ready=False), 1.0)
    assert gate.open("fl", 1.0)
    assert not gate.open("fr", 1.0)


def test_a_report_counts_from_its_arrival_to_the_timeout():
    gate = BoardGate(required=True, timeout=2.0)
    gate.take(report("fl"), 1.0)
    assert gate.open("fl", 3.0)
    assert not gate.open("fl", 3.01)
    assert not gate.open("fl", 0.9)  # the clock jumped back


def test_each_board_keeps_its_own_report_and_a_new_one_replaces_it():
    gate = BoardGate(required=True, timeout=2.0)
    gate.take(report("fl"), 1.0)
    gate.take(report("br"), 2.0)
    assert gate.open("fl", 2.0) and gate.open("br", 2.0)
    gate.take(report("fl", ready=False), 2.5)
    assert not gate.open("fl", 2.5)
    assert gate.open("br", 2.5)


def test_not_required_lets_every_wheel_through():
    assert BoardGate(required=False, timeout=2.0).open("fl", 0.0)


def test_the_flags_of_the_newest_report_are_kept():
    gate = BoardGate(required=True, timeout=2.0)
    assert gate.flags("fl") == frozenset()
    gate.take(report("fl", flags=("steer_cut",)), 1.0)
    assert gate.flags("fl") == {"steer_cut"}
    gate.take(report("fl"), 1.5)
    assert gate.flags("fl") == frozenset()


def test_a_restart_held_in_many_reports_counts_once_for_each_board():
    gate = BoardGate(required=True, timeout=2.0)

    def restarted(board, value):
        msg = report(board)
        msg.restarted = value
        return gate.take(msg, 1.0)

    assert not restarted("fl", -1)  # -1: the board does not report it
    assert restarted("fl", 1)
    assert not restarted("fl", 1)
    assert restarted("fr", 1)
    assert not restarted("fl", 0)
    assert restarted("fl", 1)  # the next restart


def test_a_short_dropout_keeps_the_wheel_for_the_grace_and_no_longer():
    gate = BoardGate(required=True, timeout=2.0, grace=0.4)
    gate.take(report("fl", ready=True), 10.0)
    gate.take(report("fl", ready=False), 10.5)
    assert gate.open("fl", 10.8)  # the dropout began at 10.5
    gate.take(report("fl", ready=False), 10.8)
    assert not gate.open("fl", 10.95)


def test_a_board_that_restarts_or_was_never_ready_gets_no_grace():
    gate = BoardGate(required=True, timeout=2.0, grace=0.4)
    gate.take(report("fl", ready=False), 10.0)
    assert not gate.open("fl", 10.1)
    gate.take(report("fl", ready=True), 11.0)
    gate.take(report("fl", ready=False, restarted=1), 11.1)
    assert not gate.open("fl", 11.2)
