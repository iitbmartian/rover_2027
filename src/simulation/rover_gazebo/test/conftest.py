"""Test setup for rover_gazebo: the controller manager the kinematics node waits for."""

import pytest
from rover_test_utils import FakeControllerManager


@pytest.fixture(scope="session")
def ros_args():
    return ["--ros-args", "-p", "rest_capture_delay:=0.2"]


@pytest.fixture(scope="session", autouse=True)
def controller_manager(ros):
    ros.add_permanent(FakeControllerManager())
