"""Hand checked case of the suspension coupling law."""

import pytest
from rover_gazebo.suspension import JOINTS, RockerCoupler

pytestmark = pytest.mark.unit


def test_the_coupler_pushes_both_joints_of_a_constraint():
    coupler = RockerCoupler([("BLS_joint", "FLS_joint", -0.5)])
    coupler.rest = [0.0]
    pos = dict.fromkeys(JOINTS, 0.0)
    pos["BLS_joint"] = 0.01  # error 0.01 rad, 80 N m of correction at 8000
    torque = dict(
        zip(
            JOINTS,
            coupler.step(pos, dict.fromkeys(JOINTS, 0.0), 0.0025, 8000.0, 0.0, 400.0, 1.0e6, 0.0),
            strict=True,
        )
    )
    assert torque["BLS_joint"] == pytest.approx(-80.0)
    assert torque["FLS_joint"] == pytest.approx(-40.0)
