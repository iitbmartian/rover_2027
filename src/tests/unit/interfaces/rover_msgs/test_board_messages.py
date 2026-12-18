"""The messages of the boards: their fields stay as they are."""

import pytest
from rover_msgs.msg import (
    ArmStatus,
    BoardHeartbeat,
    OdriveAxisCommand,
    OdriveAxisState,
    Stm32BoardCommand,
    Stm32BoardSensors,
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
        *((n, "double") for n in ("angle", "angle_range", "velocity", "current")),
        ("limit1", "int8"),
        ("limit2", "int8"),
        # the generic motor sensor frame, appended
        *(
            (n, "double")
            for n in (
                "board_time",
                "board_time_range",
                "encoder",
                "encoder_range",
                "magnet",
                "magnet_range",
                "rate",
            )
        ),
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
        ("end_zero", "int32"),
        ("end_invert", "int8"),
        ("end_limit", "int8"),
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
