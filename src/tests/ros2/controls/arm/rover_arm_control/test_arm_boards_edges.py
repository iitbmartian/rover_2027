"""arm_boards off the usual path: unstamped messages, a value outside the duty range, a board with
no health, live lock and timer changes, a silent ODrive and the stop as the process ends."""

from types import SimpleNamespace

import pytest
from rclpy.parameter import Parameter
from rover_arm_control.boards import arm_boards_node
from rover_arm_control.boards.command_lock import Verdict
from rover_msgs.msg import BoardHeartbeat, OdriveBoardState
from test_arm_boards_chain import arm_boards

pytestmark = pytest.mark.ros


@pytest.fixture
def node(ros):
    made = arm_boards()
    yield made
    made.destroy_node()


@pytest.fixture
def sent(node):
    """board -> the commands the node publishes to it."""
    found = {board: [] for board in node._commands}
    node._commands = {b: SimpleNamespace(publish=found[b].append) for b in found}
    return found


@pytest.fixture
def warnings(node, monkeypatch):
    found = []
    logger = SimpleNamespace(warn=found.append, info=lambda text: None)
    monkeypatch.setattr(node, "get_logger", lambda: logger)
    return found


def answer(node, board, verdict):
    node._locks[board].check = lambda *args: verdict


def test_a_message_with_no_stamp_has_no_age(node):
    assert node._age(OdriveBoardState().header.stamp) is None


def test_an_axis_state_with_no_stamp_is_not_judged(node, monkeypatch):
    judged = []
    monkeypatch.setattr(node, "_report", lambda *args: judged.append(args))
    node.on_axis_state("shoulder", OdriveBoardState())
    assert judged == []


def test_the_stop_at_exit_sends_the_duty_boards_zero(node, sent):
    node.stop()
    for board in ("wrist", "base"):
        assert [(m.motor1.duty, m.motor2.duty) for m in sent[board]] == [(0.0, 0.0)]
    assert [m.motor1.duty for m in sent["gripper"]] == [0.0]
    assert [m.servo for m in sent["gripper"]] == [-1.0]  # the servo holds


def test_a_duty_outside_the_range_is_not_sent(node, sent, warnings):
    answer(node, "base", Verdict.SEND)
    node._send_pair("base", {"base_1": 2.0, "base_2": 2.0}, 0.0)
    assert sent["base"] == []
    assert warnings == ["base: a command value is not a number or outside -1 to 1"]


def test_a_command_for_a_board_with_no_health_is_dropped(node, sent, warnings):
    answer(node, "base", Verdict.SEND)
    node._send_pair("base", {"base_1": 0.5, "base_2": 0.5}, 0.0)
    assert sent["base"] == []
    assert warnings == ["base: command dropped, the board is not ready"]


def test_an_axis_command_the_lock_drops_is_not_sent(node, sent, warnings):
    answer(node, "shoulder", object())
    node._send_axis("shoulder", "shoulder", {"shoulder": 0.1}, 0.0)
    assert sent["shoulder"] == []
    assert warnings == []


def test_a_lock_value_set_while_running_reaches_every_lock(node):
    configured = []
    for lock in node._locks.values():
        lock.configure = lambda *args: configured.append(args)
    result = node.set_parameters([Parameter("lock.max_command_age", value=0.75)])[0]
    assert result.successful
    assert [args[1] for args in configured] == [0.75] * len(node._locks)


def test_a_retry_period_set_while_running_replaces_the_timer(node):
    result = node.set_parameters([Parameter("timing.start_retry_period", value=0.37)])[0]
    assert result.successful
    assert node._timer.timer_period_ns == pytest.approx(0.37e9)


def test_an_odrive_never_heard_is_named_once(node, warnings):
    late = node._now() + 1e6
    node._warn_unheard("shoulder", late)
    node._warn_unheard("shoulder", late)
    assert warnings == ["no state of shoulder yet, its commands stay refused"]


@pytest.mark.parametrize("reason,shown", [("heartbeat lost", "heartbeat lost"), ("", "not ready")])
def test_an_axis_waits_with_the_reason_of_its_board(node, reason, shown):
    node._health["shoulder"] = (BoardHeartbeat(ready=False, reason=reason), node._now())
    assert node._axis_reason("shoulder", "shoulder") == shown


def test_main_stops_the_boards_on_exit(monkeypatch):
    calls = []
    run = lambda cls, **kwargs: calls.append((cls, kwargs))  # noqa: E731
    monkeypatch.setattr(arm_boards_node.NodeProcess, "run", run)
    arm_boards_node.main()
    cls = arm_boards_node.ArmBoardsNode
    assert calls == [(cls, {"on_exit": cls.stop})]


def ready_gripper(node, monkeypatch):
    answer(node, "gripper", Verdict.SEND)
    monkeypatch.setattr(node, "_health_ready", lambda board, now: True)


def test_a_gripper_motor_without_a_servo_position_gets_a_stop_and_a_reason(
    node, sent, warnings, monkeypatch
):
    ready_gripper(node, monkeypatch)
    node._send_pair("gripper", {"gripper": 0.5}, 0.0)
    assert [(m.motor1.duty, m.servo) for m in sent["gripper"]] == [(0.0, -1.0)]
    assert warnings == ["gripper: motor refused, the operator has not set the servo position yet"]
    assert node._refused == {"gripper": warnings[0].removeprefix("gripper: ")}


def test_a_gripper_motor_with_a_servo_position_goes_out_and_clears_the_refusal(
    node, sent, warnings, monkeypatch
):
    ready_gripper(node, monkeypatch)
    node._send_pair("gripper", {"gripper": 0.5}, 0.0)
    node._send_pair("gripper", {"gripper": 0.5, "gripper_servo": 0.25}, 0.0)
    assert [(m.motor1.duty, m.servo) for m in sent["gripper"]][-1] == (0.5, 0.25)
    assert node._refused == {}


def test_a_servo_move_alone_is_not_refused(node, sent, warnings, monkeypatch):
    ready_gripper(node, monkeypatch)
    node._send_pair("gripper", {"gripper_servo": 0.25}, 0.0)
    assert [(m.motor1.duty, m.servo) for m in sent["gripper"]] == [(0.0, 0.25)]
    assert warnings == []
