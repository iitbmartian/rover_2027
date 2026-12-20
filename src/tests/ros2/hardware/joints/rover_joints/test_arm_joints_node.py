"""arm_joints on a fake arm: joint states, the zero, motion, every stop, and live parameters."""

import math

import pytest
from arm_joints_rig import NAMES, ArmJointsRig, make_arm_joints
from rclpy.parameter import Parameter
from rover_fakes.arm.fake_odrive import CLOSED_LOOP, IDLE
from rover_test_utils import settle, wait_for

pytestmark = pytest.mark.ros

VERTICAL = {"shoulder": 0.0, "elbow": -1.7657}  # the pose of calibration/zero.yaml


@pytest.fixture
def running(ros):
    rig, node = ArmJointsRig(), make_arm_joints(hold_time=0.5, restart_delay=0.2)
    with ros.running(rig.arm, rig.probe, node):
        yield rig, node


@pytest.fixture
def ready(running):
    running[0].ready()
    return running


def moving(rig, joint="shoulder", speed=0.3):
    rig.speed(**{joint: speed})
    drive = rig.arm.drives[joint]
    wait_for(lambda: drive.turn_rate > 0.0 and rig.mode(joint) == "velocity", 5.0, "the motion")
    return drive


def change(node, **values):
    """The reasons of the refused changes."""
    given = [Parameter(k.replace("__", "."), value=v) for k, v in values.items()]
    return [r.reason for r in node.set_parameters(given) if not r.successful]


# -- joint states and the zero ---------------------------------------------------------------


@pytest.mark.limit(30)
def test_there_are_no_angles_before_the_zero_and_the_set_pose_after_it(running):
    rig, _ = running
    wait_for(lambda: rig.reason("elbow") == "no zero", 10.0, "the health")
    settle(0.3)
    assert rig.probe.count("arm/joint_states") == 0
    rig.ready()
    assert rig.angles() == pytest.approx(VERTICAL)
    msg = rig.probe.messages("arm/joint_states", last=1)[0]
    assert msg.header.stamp.sec > 0 and len(msg.velocity) == 2


@pytest.mark.limit(30)
def test_one_zero_at_a_time_and_an_angle_of_its_own(running):
    rig, _ = running
    wait_for(lambda: rig.reason("elbow") == "no zero", 10.0, "the health")
    assert rig.zero("elbow", 0.4).success
    wait_for(lambda: rig.angles() == pytest.approx({"elbow": 0.4}), 5.0, "the elbow alone")
    assert "no joint wrist" in rig.zero("wrist").message
    rig.arm.silent.add("shoulder")
    settle(0.6)
    refused = rig.zero()
    assert not refused.success and "shoulder" in refused.message


@pytest.mark.limit(30)
def test_a_silent_joint_is_left_out_and_the_health_says_why(ready):
    rig, _ = ready
    rig.arm.silent.add("shoulder")
    wait_for(lambda: list(rig.angles()) == ["elbow"], 5.0, "the elbow alone")
    why = "no new position of board shoulder"
    wait_for(lambda: rig.reason("shoulder") == why, 2.0, "the reason")
    rig.arm.silent.add("elbow")
    settle(0.5)
    count = rig.probe.count("arm/joint_states")
    settle(0.5)
    assert rig.probe.count("arm/joint_states") == count


@pytest.mark.limit(30)
def test_an_odrive_that_restarts_loses_its_zero_and_gets_its_gains_again(ready):
    rig, _ = ready
    drive = rig.arm.drives["elbow"]
    rig.arm.silent.add("elbow")
    settle(0.8)
    drive.restart(0.1)
    rig.arm.silent.clear()
    wait_for(lambda: list(rig.angles()) == ["shoulder"], 5.0, "the elbow without a zero")
    wait_for(lambda: drive.gains.get("pos_gain") == 20.0, 5.0, "the gains")
    rig.place(elbow=-1.7657)
    settle(0.5)
    assert drive.state == IDLE
    rig.speed(elbow=0.0)
    settle(0.2)
    rig.place(elbow=-1.7657)
    wait_for(lambda: "zero" in (rig.reason("elbow") or ""), 5.0, "the refusal")
    assert drive.state == IDLE


# -- motion ----------------------------------------------------------------------------------


@pytest.mark.limit(30)
def test_a_speed_moves_one_joint_and_the_brake_takes_it_back(ready):
    rig, _ = ready
    drive = moving(rig)
    assert drive.turn_rate == pytest.approx(0.3 * 100.0 / (2.0 * math.pi))
    assert rig.arm.drives["elbow"].state == IDLE
    rig.speed(shoulder=0.0)
    wait_for(lambda: drive.turn_rate == 0.0, 2.0, "the stop")
    assert drive.state == CLOSED_LOOP  # it holds for hold_time
    wait_for(lambda: drive.state == IDLE, 3.0, "the rest")
    assert drive.error == 0


@pytest.mark.limit(30)
def test_both_joints_follow_their_positions(ready):
    rig, _ = ready
    goals = {"shoulder": 0.08, "elbow": -1.70}
    rig.place(**goals)
    wait_for(lambda: rig.angles() == pytest.approx(goals, abs=1e-3), 8.0, "both angles")
    assert rig.mode("shoulder") == rig.mode("elbow") == "position"


@pytest.mark.limit(30)
def test_the_brake_stops_at_once_and_waits_for_a_zero_after_its_release(ready):
    rig, _ = ready
    drive = moving(rig)
    rig.brake(True)
    wait_for(lambda: drive.turn_rate == 0.0, 1.0, "the stop")
    wait_for(lambda: drive.state == IDLE, 3.0, "the rest")
    rig.brake(False)
    settle(0.5)
    assert drive.state == IDLE  # the stick is still held
    rig.speed(shoulder=0.0)
    settle(0.2)
    moving(rig)


@pytest.mark.limit(30)
def test_a_board_that_is_not_ready_stops_its_joint_only(ready):
    rig, _ = ready
    moving(rig, "elbow")
    drive = moving(rig)
    rig.speed(shoulder=0.3, elbow=0.1)
    rig.arm.ready["shoulder"] = False
    wait_for(lambda: drive.state == IDLE, 3.0, "the shoulder at rest")
    assert "not ready" in rig.reason("shoulder")
    wait_for(lambda: rig.arm.drives["elbow"].turn_rate > 0.0, 3.0, "the elbow")


@pytest.mark.limit(30)
def test_an_axis_error_shows_in_the_health_and_needs_a_zero(ready):
    rig, _ = ready
    drive = moving(rig)
    drive.fail(0x40)
    wait_for(lambda: rig.mode("shoulder") == "fault", 3.0, "the fault")
    assert "0x40" in rig.reason("shoulder")
    rig.speed(shoulder=0.0)
    wait_for(lambda: rig.mode("shoulder") == "rest", 3.0, "the rest")
    moving(rig)
    assert drive.error == 0


@pytest.mark.limit(30)
def test_a_node_that_ends_leaves_both_axes_idle(ready):
    rig, node = ready
    drive = moving(rig)
    node.stop()
    wait_for(lambda: drive.state == IDLE, 2.0, "the rest")


@pytest.mark.limit(30)
def test_a_command_without_speeds_or_for_other_joints_moves_nothing(ready):
    from sensor_msgs.msg import JointState

    rig, _ = ready
    rig.command = {}
    for msg in (
        JointState(name=[NAMES["shoulder"]], position=[0.02]),
        JointState(name=["wrist_pitch_joint"], velocity=[1.0]),
        JointState(),
    ):
        rig._commands.publish(msg)
    settle(0.5)
    assert [d.state for d in rig.arm.drives.values()] == [IDLE, IDLE]


# -- parameters --------------------------------------------------------------------------------


@pytest.mark.limit(30)
def test_a_gain_changes_while_the_joint_moves(ready):
    rig, node = ready
    drive = moving(rig)
    assert change(node, joints__shoulder__vel_gain=0.21) == []
    wait_for(lambda: drive.gains["vel_gain"] == 0.21, 2.0, "the gain")
    assert drive.turn_rate > 0.0 and rig.arm.drives["elbow"].gains["vel_gain"] != 0.21


@pytest.mark.limit(30)
def test_a_wrong_value_is_refused_and_changes_nothing(running):
    _, node = running
    for name, value in (
        ("joints.elbow.pos_gain", -1.0),
        ("joints.elbow.vel_gain", math.nan),
        ("joints.elbow.current_limit", 0.0),
        ("joints.elbow.lower", 2.5),
        ("joints.elbow.encoder", "wheel"),
        ("joints.elbow.board", "shoulder"),
        ("joints.elbow.zero.kept", True),
        ("topics.state", "hw/state"),
        ("update_rate", 0.0),
    ):
        before = node.get_parameter(name).value
        (result,) = node.set_parameters([Parameter(name, value=value)])
        assert not result.successful and result.reason, name
        assert node.get_parameter(name).value == before


@pytest.mark.limit(30)
def test_a_restart_value_rests_both_axes_and_takes_the_zeros(ready):
    rig, node = ready
    drive = moving(rig)
    assert change(node, joints__shoulder__sign=-1.0, joints__shoulder__gear_ratio=50.0) == []
    wait_for(lambda: node._restart.count == 1, 5.0, "the restart")
    wait_for(lambda: drive.state == IDLE, 2.0, "the rest")
    settle(0.5)
    assert drive.state == IDLE and rig.row("shoulder")["zero"] == "false"
    rig.speed(shoulder=0.0)
    settle(0.2)
    rig.speed(shoulder=0.3)
    wait_for(lambda: drive.turn_rate < 0.0, 5.0, "the motion the other way")
    assert drive.turn_rate == pytest.approx(-0.3 * 50.0 / (2.0 * math.pi))


@pytest.mark.limit(30)
def test_an_encoder_on_the_joint_keeps_its_zero(ros):
    rig = ArmJointsRig()
    node = make_arm_joints(
        joints__elbow__encoder="joint",
        joints__elbow__zero__kept=True,
        joints__elbow__zero__turns=-0.42,
    )
    with ros.running(rig.arm, rig.probe, node):
        wait_for(lambda: rig.angles() == pytest.approx({"elbow": 0.0}), 10.0, "the elbow's angle")
        rig.speed(elbow=0.0)
        settle(0.2)
        rig.speed(elbow=0.2)
        drive = rig.arm.drives["elbow"]
        wait_for(lambda: drive.turn_rate > 0.0, 5.0, "the motion")
        assert drive.turn_rate == pytest.approx(0.2 / (2.0 * math.pi))
