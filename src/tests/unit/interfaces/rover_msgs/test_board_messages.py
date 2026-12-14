"""The messages of the wrist and link base boards: their fields stay as they are."""

import pytest
from rover_msgs.msg import (
    BaseCommand,
    BaseReadings,
    OdriveStatus,
    WristReadings,
)

pytestmark = pytest.mark.unit


def fields(message):
    return list(message.get_fields_and_field_types().items())[1:]  # after the header


def test_commands():
    assert fields(BaseCommand) == [
        ("velocity", "float"),
        ("position", "float"),
        ("velocity_2", "float"),
    ]


def test_readings():
    assert fields(WristReadings) == [
        (n, "uint16") for n in ("quad_1", "quad_2", "current_1", "current_2")
    ]
    assert fields(BaseReadings) == [(n, "uint16") for n in ("quad_1", "quad_2", "current")]


def test_odrive_status():
    assert fields(OdriveStatus) == [
        ("axis", "string"),
        *((n, "uint32") for n in ("axis_error", "axis_state", "procedure_result")),
        *((n, "boolean") for n in ("ready", "heartbeat_lost")),
    ]
