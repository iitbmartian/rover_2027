"""The arm chain against the chain cases of support/board_cases/chains.yaml: arm/jog through
arm_joint_control in joint mode and arm_boards to the commands on hw/<board>/command, with fake
board topics. The cases give today's CAN frames; the `views` of the board books name the field each
frame byte becomes, so the same cases prove the new commands."""

import math
import struct
import time

import pytest
from arm_boards_rig import BOARDS, ODRIVES, PAIRS, ArmBoardsRig
from board_case_book import BoardCaseBook, case_file, frame_bytes
from rclpy.parameter import Parameter
from rover_arm_control.boards.arm_boards_node import ArmBoardsNode
from rover_arm_control.joint.arm_joint_control_node import ArmJointControlNode
from rover_arm_control.settings import PackageFiles
from rover_test_utils import settle, wait_for

pytestmark = pytest.mark.ros

CASES = case_file("chains")["arm_chain"]
PWM_STEP = 1.0 / 255.0  # one step of the board's PWM byte
# the field of the new messages that today's value of each board becomes
DUTY_VIEWS = {
    "wrist": ("WristCommand.vel_l", "WristCommand.vel_r"),
    "base": ("BaseCommand.velocity", "BaseCommand.velocity_2"),
}


def duty_fields(board):
    """('motor1', 'motor2') of the board, from the views of its book."""
    book = BoardCaseBook.of(board)
    fields = tuple(book.new_name(today) for today in DUTY_VIEWS[board])
    assert fields == ("motor1.duty", "motor2.duty")
    return tuple(f.split(".")[0] for f in fields)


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
    """True when the newest motion command of a board is what the frame bytes say."""
    command = rig.last(board)
    if command is None:
        return False
    if board in PAIRS:
        motors = duty_fields(board)
        got = tuple(getattr(command, m).duty for m in motors)
        return all(
            abs(g - w) <= PWM_STEP / 2 + 1e-9 for g, w in zip(got, duties_of(text), strict=True)
        )
    return command.input_velocity == pytest.approx(velocity_of(text), rel=1e-6, abs=1e-12)


def on_the_bus(rig, expect, timeout=10.0):
    """Wait until the newest command of each board is the expected one, then see it stay."""
    wait_for(
        lambda: all(matches(rig, b, d) for b, d in expect.items()), timeout, f"commands {expect}"
    )
    settle(0.3)
    assert [b for b, d in expect.items() if not matches(rig, b, d)] == []


def start_fields(frames):
    """(requested_state, control_mode, input_mode) of the start frames: type 7 and type 11."""
    state = next(frame_bytes(d) for kind, d in frames if kind == 7)
    mode = next(frame_bytes(d) for kind, d in frames if kind == 11)
    return struct.unpack("<I", state[:4])[0], *struct.unpack("<II", mode[:8])


def mode_fields(frame):
    """(control_mode, input_mode) of a controller mode frame."""
    kind, data = frame
    assert kind == 11
    return struct.unpack("<II", frame_bytes(data)[:8])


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
    nodes = (joint_control(), arm_boards())
    try:
        with ros.running(rig.probe, *nodes):
            rig.mode("joint")
            settle(1.0)  # the states of the ODrives confirm their start
            yield rig
    finally:
        for node in nodes:
            node.destroy_node()


def unlock(rig, boards=BOARDS):
    """The stick at rest: arm_joint_control sends one zero, and arm_boards sends it on to the
    boards that are ready. An ODrive that is not ready is sent no velocity, so it is left out of
    `boards`."""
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
def test_the_odrive_is_started_and_follows_the_jog_once_ready(ros):
    case = CASES["odrive_start"]
    rig = ArmBoardsRig()
    rig.status = {"shoulder": "none", "elbow": "none"}
    nodes = (joint_control(), arm_boards())
    try:
        with ros.running(rig.probe, *nodes):
            rig.mode("joint")
            wait_for(lambda: len(rig.commands("shoulder")) >= 2, 10.0, "the start sequence")
            rig.jog = {}
            settle(0.5)
            rig.jog = case["jog"]
            settle(1.0)
            assert rig.motions("shoulder") == []  # not ready: no velocity
            first = rig.commands("shoulder")[0]
            assert (first.requested_state, first.control_mode, first.input_mode) == start_fields(
                case["start_frames"]
            )
            assert math.isnan(first.input_velocity)
            rig.status = {"shoulder": "ready", "elbow": "ready"}
            on_the_bus(rig, case["then"])
    finally:
        for node in nodes:
            node.destroy_node()


@pytest.mark.limit(90)
def test_an_axis_that_is_not_ready_gets_no_velocity_and_the_other_axis_goes_on(arm):
    case = CASES["axis_not_ready"]
    arm.status[case["idle"]] = "idle"
    settle(1.0)
    unlock(arm, [b for b in BOARDS if b != case["idle"]])
    arm.jog = case["jog"]
    on_the_bus(arm, case["expect"])
    settle(case["quiet_for"])
    count = len(arm.motions(case["idle"]))
    settle(case["quiet_for"])
    assert len(arm.motions(case["idle"])) == count
    assert all(m.input_velocity == 0.0 for m in arm.motions(case["idle"]))
    waiting = arm.state().waiting
    assert f"{case['idle']}: axis state 1" in waiting


@pytest.mark.limit(90)
def test_the_velocity_mode_is_sent_again_while_the_jog_is_held(arm):
    case = CASES["mode_resend"]
    unlock(arm)
    arm.jog = case["jog"]
    settle(case["hold"])
    wanted = mode_fields(case["mode_frame"])
    modes = [
        (m.control_mode, m.input_mode) for m in arm.motions("shoulder") if m.control_mode != -1
    ]
    assert modes.count(wanted) >= case["mode_frames_at_least"]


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
    assert set(ODRIVES) <= set(arm.state().ready_boards)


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
