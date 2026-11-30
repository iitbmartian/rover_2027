"""Test setup for rover_gazebo: the suspension node captures its rest pose quickly."""

import pytest


@pytest.fixture(scope="session")
def ros_args():
    return ["--ros-args", "-p", "rest_capture_delay:=0.2"]
