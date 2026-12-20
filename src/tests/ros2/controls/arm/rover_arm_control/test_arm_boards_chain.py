"""The arm chain against the chain cases of support/board_cases/chains.yaml: arm/jog through
arm_joint_control in joint mode, then arm_boards to the commands on hw/<board>/command, and
arm_joints to the ODrives of a fake arm. A case gives the duties of a wrist or base board as a
direction byte and a PWM byte for each motor, checked on motor1.duty and motor2.duty, and an ODrive
as the bytes of its input_vel frame, checked on the speed at which its motor turns."""

import struct
import time

import pytest
from arm_boards_rig import BOARDS, PAIRS, ArmBoardsRig
from arm_joints_rig import make_arm_joints
from board_case_book import BoardCaseBook, case_file, frame_bytes
from rclpy.parameter import Parameter
from rover_arm_control.boards.arm_boards_node import ArmBoardsNode
from rover_arm_control.joint.arm_joint_control_node import ArmJointControlNode
from rover_arm_control.settings import PackageFiles
from rover_test_utils import settle, wait_for

pytestmark = pytest.mark.ros

CASES = case_file("chains")["arm_chain"]
PWM_STEP = 1.0 / 255.0  # one step of the board's PWM byte


def duties_of(text):
    """The duties of (direction, pwm, direction, pwm) bytes: direction 1 and a pwm is positive."""
    data = frame_bytes(text)
    return tuple(
        (pwm / 255.0) * (1.0 if direction else -1.0)
        for direction, pwm in ((data[0], data[1]), (data[2], data[3]))
    )


def velocity_of(text):
    """The turn/s of an input_vel frame: a float32 first. The views name it input_velocity."""
    assert "input_velocity" in BoardCaseBook.of("shoulder").new_name("ArmCommand.vel")
    return struct.unpack("<f", frame_bytes(text)[:4])[0]


def matches(rig, board, text):
    """True when a board does what the frame bytes say: its newest command, or its motor's speed."""
    if board in rig.arm.drives:
        return rig.turn_rate(board) == pytest.approx(velocity_of(text), rel=1e-6, abs=1e-12)
    command = rig.last(board)
    if command is None:
        return False
    assert board in PAIRS
    got = (command.motor1.duty, command.motor2.duty)
    return all(abs(g - w) <= PWM_STEP / 2 + 1e-9 for g, w in zip(got, duties_of(text), strict=True))


def on_the_bus(rig, expect, timeout=10.0):
    """Wait until the newest command of each board is the expected one, then see it stay."""
    wait_for(
        lambda: all(matches(rig, b, d) for b, d in expect.items()), timeout, f"commands {expect}"
    )
    settle(0.3)
    assert [b for b, d in expect.items() if not matches(rig, b, d)] == []


def joint_control():
    return ArmJointControlNode(cli_args=PackageFiles().cli_args("arm_joint_control"))


def arm_boards(**params):
    overrides = [Parameter(k, value=v) for k, v in params.items()]
    return ArmBoardsNode(
        cli_args=PackageFiles().cli_args("arm_boards"), parameter_overrides=overrides
    )


@pytest.fixture
def arm(ros):
    rig = ArmBoardsRig()
    with ros.running(rig.probe, rig.arm, joint_control(), arm_boards(), make_arm_joints()):
        rig.mode("joint")
        settle(1.0)  # the health of every board is heard
        yield rig


def unlock(rig, boards=BOARDS):
    """The stick at rest: arm_joint_control sends one zero, and arm_boards sends it on to the
    boards that are ready."""
    rig.jog = {}
    wait_for(lambda: all(rig.last(b) is not None for b in boards), 10.0, "the zero")
    settle(0.5)


@pytest.mark.parametrize("case", CASES["steady"], ids=lambda c: c["id"])
@pytest.mark.limit(90)
def test_a_jog_gives_the_commands_of_the_book(arm, case):
    unlock(arm)
    arm.jog = case["jog"]
    on_the_bus(arm, case["expect"])


@pytest.mark.limit(90)
def test_a_stick_held_from_the_start_moves_nothing_until_a_zero_unlocks_the_arm(arm):
    case = CASES["zero_unlock"]
    arm.jog = case["held"]
    settle(1.0)
    assert all(arm.last(b) is None for b in case["nothing_before"])
    arm.jog = {}
    on_the_bus(arm, case["zero_expect"])
    arm.jog = case["held"]
    on_the_bus(arm, dict(case["then"]))


@pytest.mark.limit(90)
def test_a_brake_stops_every_board_and_a_zero_after_it_unlocks_the_arm(arm):
    case = CASES["brake"]
    unlock(arm)
    arm.jog = case["jog"]
    on_the_bus(arm, case["moving"])
    start = time.monotonic()
    arm.brake(True)
    wait_for(lambda: all(matches(arm, b, d) for b, d in case["braked"].items()), 10.0, "the stop")
    assert time.monotonic() - start < case["within"] + 0.5
    on_the_bus(arm, case["braked"])  # the jog is still deflected, nothing moves
    arm.brake(False)
    settle(0.5)
    on_the_bus(arm, case["braked"])  # released, but the arm waits for a zero
    unlock(arm)
    arm.jog = case["jog"]
    on_the_bus(arm, case["moving"])


@pytest.mark.limit(90)
def test_an_axis_that_is_not_ready_stays_idle_and_the_other_axis_goes_on(arm):
    case = CASES["axis_not_ready"]
    arm.arm.ready[case["idle"]] = False
    settle(1.0)
    unlock(arm)
    arm.jog = case["jog"]
    on_the_bus(arm, case["expect"])
    settle(case["quiet_for"])
    assert (arm.arm.drives[case["idle"]].state, arm.turn_rate(case["idle"])) == (1, 0.0)


@pytest.mark.limit(90)
def test_a_board_that_loses_its_health_needs_a_zero_before_it_moves_again(arm):
    unlock(arm)
    arm.jog = {"base": 1.0}
    on_the_bus(arm, {"base": "014d 014d"})
    arm.healthy["base"] = False
    settle(0.5)
    count = len(arm.commands("base"))
    settle(0.5)
    assert len(arm.commands("base")) == count  # not ready: dropped
    assert "base" not in arm.state().ready_boards
    arm.healthy["base"] = True
    settle(0.5)
    assert len(arm.commands("base")) == count  # ready again, the held jog waits for a zero
    unlock(arm)
    # the newest command is still the one from before the loss: wait for the zero that follows it
    wait_for(lambda: len(arm.commands("base")) > count, 10.0, "the zero of the base")
    arm.jog = {"base": 1.0}
    on_the_bus(arm, {"base": "014d 014d"})
    assert sorted(arm.state().ready_boards) == sorted(BOARDS)


@pytest.mark.limit(90)
def test_the_gripper_motor_waits_for_the_operator_to_set_the_servo(arm):
    unlock(arm)
    arm.jog = {"gripper": 1.0}
    settle(1.0)
    sent = arm.commands("gripper")
    assert sent and all(m.motor1.duty == 0.0 for m in sent)  # refused: stops, no 0.5 start value
    assert all(m.servo < 0.0 for m in sent)
    assert any(w.startswith("gripper: motor refused") for w in arm.state().waiting)
    arm.jog = {"gripper_servo": 1.0}  # the operator sets the servo
    wait_for(lambda: arm.last("gripper").servo > 0.5, 10.0, "the servo position")
    arm.jog = {"gripper": 1.0}
    wait_for(lambda: arm.last("gripper").motor1.duty > 0.1, 10.0, "the gripper motor")
    assert arm.last("gripper").servo > 0.5  # the position goes with the motor
    assert not any(w.startswith("gripper:") for w in arm.state().waiting)
