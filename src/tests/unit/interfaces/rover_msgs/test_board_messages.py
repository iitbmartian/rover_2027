"""The messages of the boards: their fields stay as they are."""

import pytest
from rover_msgs.msg import (
    ArmStatus,
    BaseCommand,
    BaseReadings,
    BoardHeartbeat,
    GripperCommand,
    GripperReadings,
    OdriveAxisCommand,
    OdriveAxisState,
    OdriveStatus,
    Stm32BoardCommand,
    Stm32BoardSensors,
    Stm32BoardState,
    Stm32MotorCommand,
    Stm32MotorState,
    WristReadings,
)

pytestmark = pytest.mark.unit


def fields(message):
    return list(message.get_fields_and_field_types().items())[1:]  # after the header


def all_fields(message):
    return list(message.get_fields_and_field_types().items())


def test_commands():
    assert fields(BaseCommand) == [
        ("velocity", "float"),
        ("position", "float"),
        ("velocity_2", "float"),
    ]
    assert fields(GripperCommand) == [("motor", "float"), ("servo", "float")]


def test_readings():
    assert fields(WristReadings) == [
        (n, "uint16") for n in ("quad_1", "quad_2", "current_1", "current_2")
    ]
    assert fields(BaseReadings) == [(n, "uint16") for n in ("quad_1", "quad_2", "current")]
    assert fields(GripperReadings) == [
        (n, "uint8") for n in ("quad_1", "quad_2", "current_1", "current_2", "status")
    ]


def test_odrive_status():
    assert fields(OdriveStatus) == [
        ("axis", "string"),
        *((n, "uint32") for n in ("axis_error", "axis_state", "procedure_result")),
        *((n, "boolean") for n in ("ready", "heartbeat_lost")),
    ]


TIME = "builtin_interfaces/Time"


def test_stm32_motor_state():
    assert all_fields(Stm32MotorState) == [
        ("stamp", TIME),
        *((n, "double") for n in ("angle", "angle_range", "velocity", "current")),
        ("limit1", "int8"),
        ("limit2", "int8"),
    ]


def test_stm32_board_sensors():
    assert all_fields(Stm32BoardSensors) == [
        ("stamp", TIME),
        ("magnetic_encoder_status", "int32"),
        ("imu_status", "int32"),
        ("imu_ok", "int8"),
        ("i2c_errors", "int64"),
    ]


def test_stm32_board_state():
    assert fields(Stm32BoardState) == [
        ("board", "string"),
        ("frame", "string"),
        ("motor1", "rover_msgs/Stm32MotorState"),
        ("motor2", "rover_msgs/Stm32MotorState"),
        ("sensors", "rover_msgs/Stm32BoardSensors"),
    ]


def test_stm32_board_command():
    assert all_fields(Stm32MotorCommand) == [("duty", "double")]
    assert fields(Stm32BoardCommand) == [
        ("motor1", "rover_msgs/Stm32MotorCommand"),
        ("motor2", "rover_msgs/Stm32MotorCommand"),
        ("request_check", "boolean"),
    ]


def test_odrive_axis_state():
    assert fields(OdriveAxisState) == [
        ("board", "string"),
        ("frame", "string"),
        ("status_stamp", TIME),
        ("axis_error", "int64"),
        ("axis_state", "int32"),
        ("procedure_result", "int32"),
        ("estimates_stamp", TIME),
        ("position_estimate", "double"),
        ("velocity_estimate", "double"),
    ]


def test_odrive_axis_command():
    assert fields(OdriveAxisCommand) == [
        ("estop", "boolean"),
        ("requested_state", "int32"),
        ("control_mode", "int32"),
        ("input_mode", "int32"),
        ("input_position", "double"),
        ("velocity_feedforward", "double"),
        ("input_velocity", "double"),
    ]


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
