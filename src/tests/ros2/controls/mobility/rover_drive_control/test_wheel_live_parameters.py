"""wheel_boards live and restart parameters: a live value acts at once and keeps the state of the
commands, a restart value sends every board its zero duty on the topics in use, rebuilds once for a
burst of changes and sends zeros until an effort of zero arrives, a brake stays engaged through it,
and a bad value changes nothing."""

import math

import pytest
from rclpy.exceptions import ParameterNotDeclaredException
from rclpy.parameter import Parameter
from rover_msgs.msg import Stm32BoardCommand
from rover_test_utils import settle, wait_for
from std_msgs.msg import Bool
from test_wheel_boards_chain import node_with
from wheel_boards_rig import BoardsRig

pytestmark = pytest.mark.ros

DELAY = 0.2
MOVING = {"fr_drive": 1.0}


@pytest.fixture
def running(ros):
    rig = BoardsRig()
    node = node_with(restart_delay=DELAY)
    try:
        with ros.running(rig.probe, node):
            rig.report()
            yield rig, node
    finally:
        node.destroy_node()


def drive(rig):
    duty = rig.last_duty("fr")
    return None if duty is None else duty[1]


def change(node, **values):
    """The refused results; in the same process rclpy raises for a name the node never declared."""
    parameters = [Parameter(k.replace("__", "."), value=v) for k, v in values.items()]
    try:
        results = node.set_parameters(parameters)
    except ParameterNotDeclaredException as refused:
        return [refused]
    return [r for r in results if not r.successful]


def moving(rig):
    rig.efforts = MOVING
    wait_for(lambda: math.isclose(drive(rig) or 0.0, 0.9, abs_tol=1e-3), 10.0, "the motion")


@pytest.mark.limit(60)
def test_a_live_change_acts_at_once_and_sends_no_zero(running):
    rig, node = running
    moving(rig)
    count = len(rig.commands("fr"))
    assert not change(node, max_duty=0.5)
    wait_for(lambda: math.isclose(drive(rig), 0.5, abs_tol=1e-3), 5.0, "the new max duty")
    sent = [c[2] for c in rig.commands("fr")[count:]]
    assert all(d > 0.4 for d in sent)  # never a zero in between
    assert node._restart.count == 0


@pytest.mark.limit(60)
def test_a_live_change_keeps_a_brake_that_is_engaged(running):
    rig, node = running
    moving(rig)
    rig.brake.publish(Bool(data=True))
    wait_for(lambda: drive(rig) == 0.0, 5.0, "the brake")
    assert not change(node, max_duty=0.5, effort_timeout=0.3, health_timeout=1.0)
    settle(0.5)
    assert drive(rig) == 0.0 and node.brake


@pytest.mark.limit(60)
def test_a_restart_value_sends_zero_then_waits_for_a_zero_effort(running):
    rig, node = running
    moving(rig)
    assert not change(node, joints__fr_drive__cmd_sign=-1.0)
    wait_for(lambda: node._restart.count == 1, 10.0, "the restart")
    wait_for(lambda: drive(rig) == 0.0, 5.0, "the zero duty")
    settle(1.0)
    assert drive(rig) == 0.0  # the effort is still published: nothing moves
    rig.efforts = {}
    settle(0.5)
    rig.efforts = MOVING
    wait_for(lambda: math.isclose(drive(rig) or 0.0, -0.9, abs_tol=1e-3), 10.0, "the new sign")


@pytest.mark.limit(60)
def test_the_stop_goes_out_on_the_old_topics_before_the_new_ones_exist(running):
    rig, node = running
    moving(rig)
    rig.probe.listen("other/fr/command", Stm32BoardCommand, 5000)
    assert not change(node, topics__command="other/{w}/command")
    wait_for(lambda: node._restart.count == 1, 10.0, "the restart")
    wait_for(lambda: drive(rig) == 0.0, 5.0, "the zero duty on the old topic")
    settle(1.0)
    new = rig.probe.messages("other/fr/command")
    assert all(m.motor2.duty == 0.0 for m in new)  # the effort is held back there too
    rig.efforts = {}
    settle(0.5)
    rig.efforts = MOVING
    wait_for(
        lambda: any(
            math.isclose(m.motor2.duty, 0.9, abs_tol=1e-3)
            for m in rig.probe.messages("other/fr/command")
        ),
        10.0,
        "the motion on the new topic",
    )


@pytest.mark.limit(60)
def test_two_changes_inside_the_delay_give_one_restart(running):
    rig, node = running
    assert not change(node, joints__fr_drive__cmd_sign=-1.0)
    settle(DELAY / 4)
    assert not change(node, joints__fl_drive__cmd_sign=-1.0)
    settle(1.5)
    assert node._restart.count == 1


@pytest.mark.limit(60)
def test_a_brake_stays_engaged_through_a_restart(running):
    rig, node = running
    moving(rig)
    rig.brake.publish(Bool(data=True))
    wait_for(lambda: drive(rig) == 0.0, 5.0, "the brake")
    assert not change(node, brake_hold=True)
    wait_for(lambda: node._restart.count == 1, 10.0, "the restart")
    settle(1.0)
    assert node.brake and drive(rig) == 0.0
    rig.report()  # the report of the start is older than health_timeout by now
    rig.brake.publish(Bool(data=False))
    settle(1.0)
    assert drive(rig) == 0.0  # released, but the restart waits for a zero effort
    rig.efforts = {}
    settle(0.5)
    rig.report()
    rig.efforts = MOVING
    wait_for(lambda: math.isclose(drive(rig) or 0.0, 0.9, abs_tol=1e-3), 10.0, "the motion")


@pytest.mark.limit(60)
@pytest.mark.parametrize(
    "values",
    [
        {"max_duty": math.nan},
        {"max_duty": 1.5},
        {"deadband": -0.1},
        {"effort_timeout": math.inf},
        {"start_effort": 0.001},
        {"stop_effort": 0.5},
        {"update_rate": 1000.0},
        {"repeat_after": 5.0},
        {"restart_delay": 0.0},
        {"wheel__steer_motor": "motor2"},
        {"topics__state": "hw/state"},
        {"state_depth": 0},
        {"joints__fr_drive__cmd_sign": 2.0},
        {"feedback_source": "other"},
        {"no_such_parameter": 1.0},
    ],
)
def test_a_bad_value_is_refused_and_changes_nothing(running, values):
    rig, node = running
    names = [n.replace("__", ".") for n in values if n != "no_such_parameter"]
    before = {n: node.get_parameter(n).value for n in names if node.has_parameter(n)}
    assert change(node, **values)
    for name, value in before.items():
        assert node.get_parameter(name).value == value
    settle(DELAY * 3)
    assert node._restart.count == 0


@pytest.mark.limit(60)
def test_a_change_is_refused_whole_when_one_value_of_it_is_bad(running):
    rig, node = running
    result = node.set_parameters_atomically(
        [Parameter("max_duty", value=0.5), Parameter("effort_timeout", value=-1.0)]
    )
    assert not result.successful
    assert node.get_parameter("max_duty").value == 0.9


@pytest.mark.limit(60)
def test_the_speed_average_changes_live_and_a_bad_weight_is_refused(running):
    _, node = running
    assert not change(node, drive_speed_new_weight=0.2, drive_speed_weight_period=0.02)
    average = node.tracks["fr"]._settings.drive.average
    assert (average.new_weight, average.weight_period) == (0.2, 0.02)
    assert node._restart.count == 0
    assert change(node, drive_speed_new_weight=1.5)
    assert node.tracks["fr"]._settings.drive.average.new_weight == 0.2
