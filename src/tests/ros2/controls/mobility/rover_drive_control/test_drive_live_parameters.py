"""wheel_controller and swerve_kinematics take a change while they run: it acts in the next cycle,
keeps the loops' state, and a bad or start only value changes nothing."""

import math

import pytest
from rclpy.parameter import Parameter
from rover_drive_control.health.mobility_health_node import MobilityHealthNode
from rover_drive_control.loops.wheel_controller_node import WheelControllerNode
from rover_drive_control.settings import PackageFiles
from rover_drive_control.steering.swerve_kinematics_node import SwerveKinematicsNode
from rover_node_kit.node.live_changes import NOT_OURS, START_ONLY
from rover_test_utils import settle
from test_nodes import build

pytestmark = pytest.mark.ros


def change(node, **values):
    """(taken, reason) of one change taken whole."""
    parameters = [Parameter(k.replace("__", "."), value=v) for k, v in values.items()]
    result = node.set_parameters_atomically(parameters)
    return result.successful, result.reason


@pytest.fixture
def loops(ros):
    node = build(WheelControllerNode)
    yield node
    node.destroy_node()


@pytest.fixture
def steering(ros):
    node = build(SwerveKinematicsNode)
    yield node
    node.destroy_node()


def test_a_gain_acts_in_the_next_step_and_keeps_the_integrator(loops):
    pid = loops.ctl.pids["fl_drive"]
    pid.integral = 0.2
    assert change(loops, drive__ki=2.5, drive__kp=0.11) == (True, "")
    assert (pid.g.ki, pid.g.kp, pid.integral) == (2.5, 0.11, 0.2)
    assert loops.ctl.pids["fl_steer"].g.angular is False  # still no wrap through the back


def test_a_gain_of_one_joint_is_that_joints_alone(loops):
    assert change(loops, fl_drive__kp=0.44)[0]
    assert loops.ctl.pids["fl_drive"].g.kp == 0.44
    assert loops.ctl.pids["fr_drive"].g.kp != 0.44


@pytest.mark.parametrize(
    "values", [{"steer__kp": -1.0}, {"steer__kp": math.nan}, {"steer__out_limit": 1.5}]
)
def test_a_bad_gain_is_refused_with_its_name_and_changes_nothing(loops, values):
    before = loops.ctl.pids["fl_steer"].g
    taken, reason = change(loops, steer__kd=0.9, **values)
    assert not taken and "steer." in reason
    assert loops.ctl.pids["fl_steer"].g == before  # the good one of the group neither


def test_timeouts_switches_and_rates_follow(loops):
    assert change(loops, feedback_timeout=0.4, brake_hold=False, update_rate=50.0)[0]
    assert loops.inputs.limits.feedback_timeout == 0.4
    assert loops.machine.brake_hold is False
    assert loops.dt == 0.02 and loops.inputs.limits.period == 0.02
    assert sorted(t.timer_period_ns for t in loops.timers)[0] == 20_000_000


def test_start_only_and_unknown_names_say_so(loops):
    assert START_ONLY in change(loops, remote=True)[1]
    assert NOT_OURS in change(loops, steer__kq=1.0)[1]


def test_the_steering_takes_a_lower_speed_while_driving(ros, steering):
    session, now = steering.session, steering.get_clock().now
    session.take_velocity((5.0, 0.0, 0.0), now())  # far above any limit
    for _ in range(400):
        session.take_velocity((5.0, 0.0, 0.0), now())
        session.step(now())
    fast = steering.solver.have[0]
    assert change(steering, max_speed=fast / 2) == (True, "")
    session.step(now())
    assert fast / 2 < steering.solver.have[0] < fast  # it ramps down, no jump
    for _ in range(400):
        session.take_velocity((5.0, 0.0, 0.0), now())
        session.step(now())
    assert steering.solver.have[0] == pytest.approx(fast / 2)


def test_the_steering_timeouts_follow_and_the_modes_stay(steering):
    assert change(steering, command_timeout=0.9, release_settle=0.3)[0]
    assert steering.session.velocity.timeout == steering.session.aim.rate.timeout == 0.9
    assert steering.session.gate.settle == 0.3
    assert START_ONLY in change(steering, mode="crab")[1]


def test_both_nodes_keep_running_after_a_change_of_their_rates(ros, loops, steering):
    with ros.running(loops, steering):
        assert change(loops, update_rate=80.0, state_rate=5.0)[0]
        assert change(steering, update_rate=40.0)[0]
        settle(0.3)
        assert len(list(loops.timers)) == len({id(t) for t in loops.timers})


def test_the_health_judges_by_the_new_age_and_keeps_what_it_heard(ros):
    node = MobilityHealthNode(cli_args=PackageFiles().cli_args("mobility_health"))
    try:
        node.health.take_setpoints(1.0)
        assert change(node, setpoint_timeout=9.0, zero_command=0.5) == (True, "")
        assert node.health.limits.setpoint_timeout == 9.0 and node.zero_command == 0.5
        assert START_ONLY in change(node, publish_rate=3.0)[1]
    finally:
        node.destroy_node()
