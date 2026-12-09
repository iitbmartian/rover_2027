"""ContextSwitch and CentreGate: changing between drive and arm without a jump."""

import pytest
from rover_teleop.mapping.context_switch import ContextSwitch
from rover_teleop.shaping.centre_gate import CentreGate

pytestmark = pytest.mark.unit


def test_the_first_context_is_in_use_at_start_and_the_next_one_follows_in_a_ring():
    switch = ContextSwitch(("drive", "arm"))
    assert switch.current == "drive"
    assert [switch.step(), switch.step(), switch.step()] == ["arm", "drive", "arm"]
    assert switch.current == "arm"


def test_a_switch_without_contexts_is_refused():
    with pytest.raises(ValueError):
        ContextSwitch(())


def test_a_gate_that_was_never_closed_passes_at_once():
    assert CentreGate().passes(centred=False)


def test_a_closed_gate_waits_for_centred_input_and_then_stays_open():
    gate = CentreGate()
    gate.close()
    assert not gate.passes(centred=False)
    assert not gate.passes(centred=False)
    assert gate.passes(centred=True)
    assert gate.passes(centred=False)


def test_closing_again_makes_it_wait_again():
    gate = CentreGate()
    gate.close()
    gate.passes(centred=True)
    gate.close()
    assert not gate.passes(centred=False)
