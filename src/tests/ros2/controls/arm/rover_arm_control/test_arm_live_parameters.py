"""arm_boards live and restart parameters: a live value acts at once and the locks keep holding, a
restart value sends every board its stop, rebuilds once for a burst of changes and holds motion
until a zero command, a brake stays engaged through it, and a bad value changes nothing."""

import math

import pytest
from arm_boards_rig import ArmBoardsRig
from rclpy.exceptions import ParameterNotDeclaredException
from rclpy.parameter import Parameter
from rover_test_utils import settle, wait_for
from test_arm_boards_chain import arm_boards, joint_control, unlock

pytestmark = pytest.mark.ros

DELAY = 0.2


@pytest.fixture
def running(ros):
    rig = ArmBoardsRig()
    nodes = (joint_control(), arm_boards(restart_delay=DELAY))
    try:
        with ros.running(rig.probe, *nodes):
            rig.mode("joint")
            settle(1.0)
            unlock(rig)
            yield rig, nodes[1]
    finally:
        for node in nodes:
            node.destroy_node()


def duty(rig, board="base"):
    command = rig.last(board)
    return None if command is None else command.motor1.duty


def change(node, **values):
    """The refused results; in the same process rclpy raises for a name the node never declared."""
    try:
        results = node.set_parameters(
            [Parameter(k.replace("__", "."), value=v) for k, v in values.items()]
        )
    except ParameterNotDeclaredException as refused:
        return [refused]
    return [r for r in results if not r.successful]


@pytest.mark.limit(90)
def test_a_live_change_acts_at_once_and_sends_no_stop(running):
    rig, node = running
    rig.jog = {"base": 1.0}
    wait_for(lambda: (duty(rig) or 0.0) > 0.2, 10.0, "the motion")
    count = len(rig.commands("base"))
    assert not change(node, lock__max_command_age=0.4)
    settle(0.5)
    sent = [m.motor1.duty for m in rig.commands("base")[count:]]
    assert sent and all(d > 0.2 for d in sent)  # no zero in between, the motion goes on
    assert node._restart.count == 0


@pytest.mark.limit(90)
def test_a_restart_value_sends_the_stop_then_waits_for_a_zero_command(running):
    rig, node = running
    rig.jog = {"base": 1.0}
    wait_for(lambda: (duty(rig) or 0.0) > 0.2, 10.0, "the motion")
    assert not change(node, motors__base_1__sign=-1.0)
    wait_for(lambda: node._restart.count == 1, 10.0, "the restart")
    wait_for(lambda: duty(rig) == 0.0, 10.0, "the stop")
    settle(1.0)
    assert duty(rig) == 0.0  # the stick is still deflected: nothing moves
    rig.jog = {}
    settle(0.5)
    rig.jog = {"base": 1.0}
    wait_for(lambda: (duty(rig) or 0.0) < -0.2, 10.0, "the motion with the new sign")


@pytest.mark.limit(90)
def test_two_changes_inside_the_delay_give_one_restart(running):
    rig, node = running
    assert not change(node, motors__base_1__sign=-1.0)
    settle(DELAY / 4)
    assert not change(node, motors__base_2__sign=-1.0)
    settle(1.5)
    assert node._restart.count == 1


@pytest.mark.limit(90)
def test_a_brake_stays_engaged_through_a_restart(running):
    rig, node = running
    rig.jog = {"base": 1.0}
    wait_for(lambda: (duty(rig) or 0.0) > 0.2, 10.0, "the motion")
    rig.brake(True)
    wait_for(lambda: duty(rig) == 0.0, 10.0, "the stop")
    assert not change(node, axes__shoulder__gear_ratio=80.0)
    wait_for(lambda: node._restart.count == 1, 10.0, "the restart")
    settle(1.0)
    assert node.brake and duty(rig) == 0.0
    rig.jog = {}
    settle(0.5)
    rig.jog = {"base": 1.0}
    settle(1.0)
    assert duty(rig) == 0.0  # still braked
    rig.brake(False)
    rig.jog = {}
    settle(0.5)
    rig.jog = {"base": 1.0}
    wait_for(lambda: (duty(rig) or 0.0) > 0.2, 10.0, "the motion after the release")


@pytest.mark.limit(60)
@pytest.mark.parametrize(
    "values",
    [
        {"timing__status_timeout": math.nan},
        {"timing__health_timeout": -1.0},
        {"lock__max_command_age": -0.1},
        {"axes__elbow__max_velocity": -1.0},
        {"axes__shoulder__gear_ratio": 0.0},
        {"motors__wrist_l__motor": "motor3"},
        {"restart_delay": 0.0},
        {"no_such_parameter": 1.0},
    ],
)
def test_a_bad_value_is_refused_and_changes_nothing(running, values):
    rig, node = running
    before = {
        name: node.get_parameter(name.replace("__", ".")).value
        for name in values
        if name != "no_such_parameter"
    }
    assert change(node, **values)
    assert node._restart.count == 0
    for name, value in before.items():
        assert node.get_parameter(name.replace("__", ".")).value == value
    settle(DELAY * 3)
    assert node._restart.count == 0


@pytest.mark.limit(60)
def test_a_change_is_refused_whole_when_one_value_of_it_is_bad(running):
    rig, node = running
    result = node.set_parameters_atomically(
        [
            Parameter("lock.max_command_age", value=0.3),
            Parameter("timing.status_timeout", value=-1.0),
        ]
    )
    assert not result.successful
    assert node.get_parameter("lock.max_command_age").value == 0.5
