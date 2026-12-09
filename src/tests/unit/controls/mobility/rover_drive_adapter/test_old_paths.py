"""The old import paths still work and are the new objects. Delete this file in step 2W."""

import importlib

import pytest

pytestmark = pytest.mark.unit

OLD_TO_NEW = {
    "rover_drive_adapter.joints.joint_names": "rover_drive_joints.joint_names",
    "rover_drive_adapter.messages.feedback_subscription": (
        "rover_drive_joints.messages.feedback_subscription"
    ),
    "rover_drive_adapter.messages.joint_state_msg": "rover_drive_joints.messages.joint_state_msg",
    "rover_drive_adapter.messages.wheel_feedback_msg": (
        "rover_drive_joints.messages.wheel_feedback_msg"
    ),
    "rover_drive_adapter.motor.joint_plant": "rover_motor_model.joint_plant",
    "rover_drive_adapter.motor.motor_model": "rover_motor_model.motor_model",
    "rover_drive_adapter.motor.motor_parameters": "rover_motor_model.motor_parameters",
    "rover_drive_adapter.motor.motor_settings": "rover_motor_model.motor_settings",
}


@pytest.mark.parametrize("old, new", OLD_TO_NEW.items())
def test_an_old_path_gives_the_new_objects(old, new):
    old_module, new_module = importlib.import_module(old), importlib.import_module(new)
    public = [n for n in vars(new_module) if not n.startswith("_") and n != "annotations"]
    defined_there = [n for n in public if getattr(getattr(new_module, n), "__module__", new) == new]
    assert defined_there, f"{new} defines nothing public"
    for name in defined_there:
        assert getattr(old_module, name) is getattr(new_module, name)
