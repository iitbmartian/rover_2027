"""The ODrive part of today's arm chain against the chain cases of support/board_cases/chains.yaml:
arm/jog through arm_joint_control in joint mode and the ODrive actuator nodes of rover_actuators to
the frames on can/<board>/tx. The wrist and the link base are tested through arm_boards, in
test_arm_boards_chain.py."""

import time

import pytest
from arm_chain_rig import ArmRig
from board_case_book import case_file, frame_bytes
from rover_arm_control.joint.arm_joint_control_node import ArmJointControlNode
from rover_arm_control.settings import PackageFiles
from rover_test_utils import settle, wait_for

pytestmark = pytest.mark.ros

ODRIVES = ("shoulder", "elbow")
CASES = case_file("chains")["arm_chain"]


def odrives(boards):
    """The entries of a case dict that name an ODrive board."""
    return {b: d for b, d in boards.items() if b in ODRIVES}


@pytest.fixture
def arm(ros):
    rig = ArmRig()
    node = ArmJointControlNode(cli_args=PackageFiles().cli_args("arm_joint_control"))
    try:
        with ros.running(rig.probe, node), rig.nodes():
            rig.mode("joint")
            settle(1.5)  # the heartbeats of the ODrives confirm their start
            yield rig
    finally:
        node.destroy_node()


def unlock(rig, boards=ODRIVES):
    """The stick at rest: arm_joint_control sends one zero to every board. An ODrive that is not
    ready is sent no velocity, so it is left out of `boards`."""
    rig.jog = {}
    wait_for(lambda: all(rig.last(b) is not None for b in boards), 10.0, "the zero")
    settle(0.5)


def on_the_bus(rig, expect, timeout=10.0):
    """Wait until the newest motion frame of each board is the expected one, then see it stay."""
    wait_for(
        lambda: all(rig.last(b) == frame_bytes(d) for b, d in expect.items()),
        timeout,
        f"the frames {expect}",
    )
    settle(0.3)
    got = {b: rig.last(b).hex() for b in expect}
    assert got == {b: frame_bytes(d).hex() for b, d in expect.items()}


@pytest.mark.parametrize("case", CASES["steady"], ids=lambda c: c["id"])
@pytest.mark.limit(90)
def test_a_jog_gives_the_frames_of_the_book(arm, case):
    unlock(arm)
    arm.jog = case["jog"]
    on_the_bus(arm, odrives(case["expect"]))


@pytest.mark.limit(90)
def test_a_stick_held_from_the_start_moves_nothing_until_a_zero_unlocks_the_arm(arm):
    case = CASES["zero_unlock"]
    arm.jog = {"shoulder": 1.0}
    settle(1.0)
    assert all(arm.last(b) is None for b in ODRIVES)
    arm.jog = {}
    on_the_bus(arm, odrives(case["zero_expect"]))
    arm.jog = {"shoulder": 1.0}
    on_the_bus(arm, {"shoulder": "4576 f43e 0000 0000"})


@pytest.mark.limit(90)
def test_a_brake_stops_every_board_and_a_zero_after_it_unlocks_the_arm(arm):
    case = CASES["brake"]
    unlock(arm)
    arm.jog = {"shoulder": 1.0}
    on_the_bus(arm, odrives(case["moving"]))
    start = time.monotonic()
    arm.brake(True)
    braked = odrives(case["braked"])
    wait_for(
        lambda: all(arm.last(b) == frame_bytes(d) for b, d in braked.items()), 10.0, "the stop"
    )
    assert time.monotonic() - start < case["within"] + 0.5
    on_the_bus(arm, braked)  # the jog is still deflected, nothing moves
    arm.brake(False)
    settle(0.5)
    on_the_bus(arm, braked)  # released, but the arm waits for a zero
    unlock(arm)
    arm.jog = {"shoulder": 1.0}
    on_the_bus(arm, odrives(case["moving"]))


@pytest.mark.limit(90)
def test_the_odrive_is_started_and_follows_the_jog_once_ready(ros):
    case = CASES["odrive_start"]
    rig = ArmRig()
    rig.status = {"shoulder": "none", "elbow": "none"}
    node = ArmJointControlNode(cli_args=PackageFiles().cli_args("arm_joint_control"))
    try:
        with ros.running(rig.probe, node), rig.nodes():
            rig.mode("joint")
            wait_for(lambda: len(rig.frames("shoulder", 11)) >= 2, 10.0, "the start sequence")
            rig.jog = {}
            settle(0.5)
            rig.jog = case["jog"]
            settle(1.0)
            assert rig.frames("shoulder", 13) == []  # not ready: no velocity
            first = [
                (m.type, bytes(m.data[: m.length])) for m in rig.probe.messages("can/shoulder/tx")
            ]
            assert first[:2] == [(k, frame_bytes(d)) for k, d in case["start_frames"]]
            rig.status = {"shoulder": "ready", "elbow": "ready"}
            on_the_bus(rig, case["then"])
    finally:
        node.destroy_node()


@pytest.mark.limit(90)
def test_an_axis_that_is_not_ready_gets_no_velocity_and_the_other_axis_goes_on(arm):
    case = CASES["axis_not_ready"]
    arm.status[case["idle"]] = "idle"
    settle(1.0)
    unlock(arm, [b for b in ODRIVES if b != case["idle"]])
    arm.jog = case["jog"]
    on_the_bus(arm, case["expect"])
    settle(case["quiet_for"])
    count = len(arm.frames(case["idle"], 13))
    settle(case["quiet_for"])
    assert len(arm.frames(case["idle"], 13)) == count
    assert all(d == bytes(8) for d in arm.frames(case["idle"], 13))


@pytest.mark.limit(90)
def test_the_velocity_mode_is_sent_again_while_the_jog_is_held(arm):
    case = CASES["mode_resend"]
    unlock(arm)
    arm.jog = case["jog"]
    settle(case["hold"])
    kind, data = case["mode_frame"]
    assert arm.frames("shoulder", kind).count(frame_bytes(data)) >= case["mode_frames_at_least"]
