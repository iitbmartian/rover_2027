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


def test_drive_status():
    from rover_msgs.msg import DriveStatus

    msg = DriveStatus(state=DriveStatus.BRAKING, brake=True, reason="brake")
    assert msg.state == 3 and DriveStatus.SETPOINTS_STALE == 6
    assert (DriveStatus.INIT, DriveStatus.RUNNING, DriveStatus.BRAKE_CUT) == (0, 1, 2)


def test_drive_status_fields_use_the_brake_naming():
    from rover_msgs.msg import DriveStatus

    assert DriveStatus.get_fields_and_field_types() == {
        "header": "std_msgs/Header",
        "state": "uint8",
        "brake": "boolean",
        "steer_mode": "string",
        "reason": "string",
    }
    assert not hasattr(DriveStatus, "ESTOP") and not hasattr(DriveStatus, "DISARMED")


def test_the_deprecated_drive_state_is_kept_unchanged():
    """Messages are append only: DriveState stays for a deprecation period, as it was."""
    from rover_msgs.msg import DriveState

    assert list(DriveState.get_fields_and_field_types()) == [
        "header",
        "state",
        "estop",
        "steer_mode",
        "reason",
    ]
    assert (DriveState.ESTOP, DriveState.BRAKING, DriveState.SETPOINTS_STALE) == (2, 3, 6)
    assert not hasattr(DriveState, "DISARMED")


def test_wheel_module_state_limit_flags():
    from rover_msgs.msg import WheelModuleState

    assert (WheelModuleState.LIMIT_LEFT, WheelModuleState.STEER_CUT) == (256, 1024)
