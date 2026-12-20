"""The wheel joints turn the same way as before they were renamed and their signs made +1.

Before, robot_state_publisher read joint_states of model_joints, which gave each joint the value
sign * (the drive stack's value), the sign being steer_sign or drive_sign of rover_kinematics.yaml.
Now it reads the drive stack's values as they are, so the axis of each joint is turned by its sign.
The physical rotation of a joint is its value times its axis: it must come out the same.
"""

import re
from pathlib import Path

import pytest

pytestmark = pytest.mark.unit

BODY = Path(__file__).parents[4] / "description" / "rover_description" / "urdf" / "rover_body.xacro"

# the model as it was: joint name, axis in the file, the sign model_joints applied to its value
BEFORE = {
    "fl_steer": ("FLE_joint", (0, -1, 0), -1),
    "fr_steer": ("FRE_joint", (0, -1, 0), -1),
    "bl_steer": ("BLE_joint", (0, -1, 0), -1),
    "br_steer": ("BRE_joint", (0, -1, 0), -1),
    "fl_drive": ("FLD_joint", (0, 0, 1), 1),
    "fr_drive": ("FRD_joint", (0, 0, 1), 1),
    "bl_drive": ("BLD_joint", (0, 0, 1), 1),
    "br_drive": ("BRD_joint", (0, 0, -1), -1),
}


def axes():
    """{joint name: axis} of the joints of the body file."""
    text = BODY.read_text(encoding="utf-8")
    found = {}
    for block in text.split("</joint>"):  # a joint without an axis must not take the next one
        name = re.search(r'<joint name="([^"]+)"', block)
        axis = re.search(r'<axis xyz="([^"]+)"/>', block)
        if name and axis:
            found[name.group(1)] = tuple(float(v) for v in axis.group(1).split())
    return found


@pytest.mark.parametrize("joint", sorted(BEFORE))
def test_a_wheel_joint_turns_as_it_did_before_for_the_same_drive_value(joint):
    old_name, old_axis, sign = BEFORE[joint]
    value = 0.7  # what mobility/joint_states says: left and forward are positive
    before = [sign * value * a for a in old_axis]  # the old model's rotation vector
    now = [value * a for a in axes()[joint]]
    assert now == pytest.approx(before)


def test_every_wheel_joint_has_its_new_name_and_the_old_ones_are_gone():
    found = axes()
    assert set(BEFORE) <= set(found)
    assert not {old for old, _, _ in BEFORE.values()} & set(found)


def test_every_steering_joint_has_one_axis_and_every_drive_joint_another():
    # the export is Y up: +y is up, so a positive steering value turns left
    found = axes()
    assert {found[f"{w}_steer"] for w in ("fl", "fr", "bl", "br")} == {(0.0, 1.0, 0.0)}
    assert {found[f"{w}_drive"] for w in ("fl", "fr", "bl", "br")} == {(0.0, 0.0, 1.0)}
