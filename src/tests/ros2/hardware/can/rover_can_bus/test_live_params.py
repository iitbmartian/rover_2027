"""Parameters set while can_bus and can_manager run: a live value takes effect at once and reads
back, a refused value changes nothing. Tests that need the bus are skipped where vcan0 does not
exist."""

# ruff: noqa: F811  (the pytest fixtures are imported and then named as arguments)

import time

import pytest
from can_boards import SAFE_AT_START
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rover_msgs.msg import BoardHealth
from rover_test_utils import Probe, settle, wait_for
from test_can_bus import (  # noqa: F401  (boards is a fixture)
    COMMAND,
    DRIVE_FR,
    MOTORS,
    SAFE,
    boards,
    frame,
    running_node,
    state_of,
)
from test_can_manager import NODES, bus, fakes, manager_argv, running  # noqa: F401

pytestmark = pytest.mark.ros

DRIVER_NODE = "can_bus_can0"
MANAGER_NODE = "can_manager_can0"


def parameter_value(value):
    if isinstance(value, bool):
        return ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=value)
    if isinstance(value, int):
        return ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=value)
    if isinstance(value, float):
        return ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=value)
    return ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=value)


def set_parameter(probe, node, name, value):
    """The result of setting one parameter through the node's service: .successful and .reason."""
    request = SetParameters.Request(parameters=[Parameter(name=name, value=parameter_value(value))])
    return probe.call(SetParameters, f"{node}/set_parameters", request).results[0]


def get_parameter(probe, node, name):
    request = GetParameters.Request(names=[name])
    return probe.call(GetParameters, f"{node}/get_parameters", request).values[0]


@pytest.mark.limit(40)
def test_a_live_value_of_the_driver_takes_effect_while_it_runs(ros, boards):
    probe = Probe()
    client = probe.create_client(GetState, f"{DRIVER_NODE}/get_state")
    with running_node(ros, probe, command_timeout=30.0) as (_, tx):
        for ident, data in SAFE_AT_START.items():
            boards.wait_for_frame(ident, data)
        result = set_parameter(probe, DRIVER_NODE, "command_timeout", 0.2)
        assert result.successful, result.reason
        assert get_parameter(probe, DRIVER_NODE, "command_timeout").double_value == 0.2
        tx.publish(frame(1, MOTORS, COMMAND))
        sent = boards.wait_for_frame(DRIVE_FR, COMMAND)
        # one command, then silence: with the old 30 s there would be no safe frame in 3 s
        boards.wait_for_frame(DRIVE_FR, SAFE, since=sent, timeout=3.0)
        assert state_of(probe, client) == State.PRIMARY_STATE_ACTIVE


@pytest.mark.limit(40)
def test_the_driver_refuses_bad_and_unknown_values_and_keeps_the_old_one(ros, boards):
    probe = Probe()
    with running_node(ros, probe):
        before = get_parameter(probe, DRIVER_NODE, "command_timeout").double_value
        for value in (float("nan"), -1.0, 0.0):
            result = set_parameter(probe, DRIVER_NODE, "command_timeout", value)
            assert not result.successful
            assert "command_timeout" in result.reason, result.reason
        assert not set_parameter(probe, DRIVER_NODE, "no_such_parameter", 1.0).successful
        assert get_parameter(probe, DRIVER_NODE, "command_timeout").double_value == before


@pytest.mark.limit(60)
def test_a_live_value_of_the_manager_takes_effect_while_it_runs(ros, bus, fakes, tmp_path):
    with running(ros, manager_argv(tmp_path)) as manager:
        probe = manager.probe
        for name in NODES:
            manager.wait_state(name, BoardHealth.HEALTHY)
        result = set_parameter(probe, MANAGER_NODE, "silent_after", 0.3)
        assert result.successful, result.reason
        assert get_parameter(probe, MANAGER_NODE, "silent_after").double_value == 0.3
        fakes.silent = {"elbow"}
        silent_since = time.monotonic()
        manager.wait_state("elbow", BoardHealth.LOST, timeout=3.0)
        # the file says 1.0 s: only the new value gets there sooner
        assert time.monotonic() - silent_since < 0.9


@pytest.mark.limit(60)
def test_the_manager_refuses_bad_and_unknown_values_and_keeps_the_old_one(
    ros, bus, fakes, tmp_path
):
    with running(ros, manager_argv(tmp_path)) as manager:
        probe = manager.probe
        before = get_parameter(probe, MANAGER_NODE, "publish_rate").double_value
        for name, value in (("publish_rate", float("nan")), ("publish_rate", -2.0)):
            result = set_parameter(probe, MANAGER_NODE, name, value)
            assert not result.successful
            assert name in result.reason, result.reason
        assert not set_parameter(probe, MANAGER_NODE, "log_files", 0).successful
        assert not set_parameter(probe, MANAGER_NODE, "no_such_parameter", 1.0).successful
        settle(0.3)
        assert get_parameter(probe, MANAGER_NODE, "publish_rate").double_value == before
        wait_for(lambda: manager.health() is not None, 5.0, "health after the refused values")
