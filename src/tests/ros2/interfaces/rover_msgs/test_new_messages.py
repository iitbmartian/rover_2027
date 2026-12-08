"""The wheel board and drive state messages are built and import with their fields and constants."""

import pytest

pytestmark = pytest.mark.ros


def test_wheel_board_state():
    from rover_msgs.msg import WheelBoardState

    msg = WheelBoardState(wheel="fr", drive_velocity=1.5, steer_angle=-0.2, drive_current=0.5)
    msg.flags = WheelBoardState.READY | WheelBoardState.STEER_CUT
    assert msg.flags == 9 and msg.steer_current == 0.0


def test_wheel_limit_event():
    from rover_msgs.msg import WheelLimitEvent

    assert WheelLimitEvent(wheel="bl", left=True).right is False


def test_drive_state():
    from rover_msgs.msg import DriveState

    msg = DriveState(state=DriveState.BRAKING, armed=True, reason="e-stop")
    assert msg.state == 4 and DriveState.SETPOINTS_STALE == 7


def test_wheel_module_state_limit_flags():
    from rover_msgs.msg import WheelModuleState

    assert (WheelModuleState.LIMIT_LEFT, WheelModuleState.STEER_CUT) == (256, 1024)
