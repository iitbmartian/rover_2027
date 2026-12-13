"""The commands that start a simulator and what its target lacks."""

import pytest
from localisation_testing.simulators import gazebo_command, odometry_command

pytestmark = pytest.mark.unit


def test_gazebo_needs_the_drive_stacks_wheel_odometry_started_on_the_side():
    # rover_bringup starts it for Unity, not for Gazebo, and both wheel inputs read its topic
    command = odometry_command()
    assert command[:3] == ["ros2", "launch", "rover_drive_control"]
    assert "nodes:=wheel_odometry" in command
    assert "use_sim_time:=true" in command
    assert not any("wheel_odometry" in part for part in gazebo_command("flat"))
