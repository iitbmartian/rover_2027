"""The messages of the boards: their fields stay as they are."""

import pytest
from rover_msgs.msg import (
    ArmStatus,
    BoardHeartbeat,
    OdriveBoardCommand,
    OdriveBoardState,
    Stm32BoardCommand,
    Stm32BoardState,
    Stm32MotorCommand,
    Stm32MotorState,
)

pytestmark = pytest.mark.unit


def fields(message):
    return list(message.get_fields_and_field_types().items())[1:]  # after the header


def all_fields(message):
    return list(message.get_fields_and_field_types().items())


TIME = "builtin_interfaces/Time"


def test_stm32_motor_state():
    assert all_fields(Stm32MotorState) == [
        ("stamp", TIME),
        ("current", "double"),
        ("limit1", "int8"),
        ("limit2", "int8"),
        ("board_time", "double"),
        ("board_time_range", "double"),
        ("encoder", "rover_msgs/Stm32Encoder"),
        ("magnetic_encoder", "rover_msgs/Stm32MagneticEncoder"),
        ("imu", "rover_msgs/Stm32Imu"),
    ]


def test_stm32_board_state():
    assert fields(Stm32BoardState) == [
        ("board", "string"),
        ("motor1", "rover_msgs/Stm32MotorState"),
        ("motor2", "rover_msgs/Stm32MotorState"),
    ]


def test_stm32_board_command():
    assert all_fields(Stm32MotorCommand) == [("duty", "double")]
    assert fields(Stm32BoardCommand) == [
        ("motor1", "rover_msgs/Stm32MotorCommand"),
        ("motor2", "rover_msgs/Stm32MotorCommand"),
    ]


def test_odrive_axis_state():
    assert fields(OdriveBoardState) == [
        ("board", "string"),
        ("axis_error", "int64"),
        ("axis_state", "int32"),
        ("procedure_result", "int32"),
        ("position_estimate", "double"),
        ("velocity_estimate", "double"),
        ("estimate_stamp", TIME),
    ]


def test_odrive_axis_command():
    assert fields(OdriveBoardCommand) == [
        ("requested_state", "int32"),
        ("control_mode", "int32"),
        ("input_mode", "int32"),
        ("input_velocity", "double"),
        ("input_position", "double"),
        ("velocity_feedforward", "double"),
        ("pos_gain", "double"),
        ("vel_gain", "double"),
        ("vel_integrator_gain", "double"),
        ("velocity_limit", "double"),
        ("current_limit", "double"),
        ("clear_errors", "boolean"),
    ]


def test_an_odrive_command_left_alone_sets_no_gain_limit_or_error():
    command = OdriveBoardCommand()
    gains = (command.pos_gain, command.vel_gain, command.vel_integrator_gain)
    assert (*gains, command.velocity_limit, command.current_limit) == (-1.0,) * 5
    assert not command.clear_errors


def test_board_heartbeat():
    assert fields(BoardHeartbeat) == [
        ("board", "string"),
        ("ready", "boolean"),
        ("reason", "string"),
        ("heartbeat_delay", "double"),
        ("last_age", "double"),
        ("wrong_replies", "uint64"),
        ("restarted", "int8"),
        ("protocol_version", "int32"),
        ("config_hash", "int64"),
        ("flags", "sequence<string>"),
    ]


def test_arm_status():
    assert fields(ArmStatus) == [
        ("mode", "string"),
        ("brake", "boolean"),
        ("ready_boards", "sequence<string>"),
        ("waiting", "sequence<string>"),
    ]
