"""The steering mode service and the list of modes. Field names and types are pinned."""

import pytest
from rclpy.serialization import deserialize_message, serialize_message
from rover_msgs.msg import SteerModeRoles, SteerModes
from rover_msgs.srv import SetSteerMode

pytestmark = pytest.mark.unit


def test_the_service_takes_a_name_and_answers_with_success_and_a_reason():
    assert SetSteerMode.Request.get_fields_and_field_types() == {"mode": "string"}
    assert SetSteerMode.Response.get_fields_and_field_types() == {
        "success": "boolean",
        "message": "string",
    }


def test_a_mode_row_names_what_each_operator_axis_does():
    assert SteerModeRoles.get_fields_and_field_types() == {
        "name": "string",
        "linear_x": "string",
        "linear_y": "string",
        "angular_z": "string",
    }


def test_the_list_keeps_its_order_through_serialisation():
    rows = [
        SteerModeRoles(name="crab", linear_x="speed", linear_y="speed", angular_z="none"),
        SteerModeRoles(name="spot", linear_x="none", linear_y="none", angular_z="spin"),
    ]
    back = deserialize_message(serialize_message(SteerModes(modes=rows)), SteerModes)
    assert [m.name for m in back.modes] == ["crab", "spot"]
    assert back.modes[1].angular_z == "spin"
