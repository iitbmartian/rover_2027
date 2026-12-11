"""After a stop the arm waits for the stick at rest: a held jog is ignored, the first jog at rest
asks for the unlock zero, and the jogs after it move the arm."""

import pytest
from rover_arm_control.joint.jog_intent import JogIntent
from rover_arm_control.joint.neutral_gate import Admit, NeutralGate

pytestmark = pytest.mark.unit

HELD = JogIntent({"base": 1.0, "shoulder": 0.0})
AT_REST = JogIntent({"base": 0.0, "shoulder": 0.0}, brake=True)


def test_a_held_jog_after_the_start_is_ignored_for_as_long_as_it_is_held():
    gate = NeutralGate()
    assert [gate.admit(HELD) for _ in range(50)] == [Admit.IGNORE] * 50


def test_a_jog_at_rest_unlocks_once_and_a_deflection_after_it_moves_the_arm():
    gate = NeutralGate()
    assert gate.admit(HELD) is Admit.IGNORE
    assert gate.admit(AT_REST) is Admit.UNLOCK
    assert gate.admit(AT_REST) is Admit.TAKE  # one zero, not one per jog at rest
    assert gate.admit(HELD) is Admit.TAKE


def test_a_stop_shuts_the_gate_again():
    gate = NeutralGate()
    gate.admit(AT_REST)
    assert gate.admit(HELD) is Admit.TAKE
    gate.shut()  # an e-stop or leaving joint mode, with the stick still held
    assert gate.admit(HELD) is Admit.IGNORE
    assert gate.admit(AT_REST) is Admit.UNLOCK
    assert gate.admit(HELD) is Admit.TAKE


def test_the_brake_alone_is_not_a_deflection():
    gate = NeutralGate()
    assert gate.admit(JogIntent({}, brake=True)) is Admit.UNLOCK
