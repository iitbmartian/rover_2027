"""The eight joints of the drive, steering first, each in the wheel order."""

from rover_node_kit.values.wheels import WHEELS

STEER_JOINTS = tuple(f"{w}_steer" for w in WHEELS)
DRIVE_JOINTS = tuple(f"{w}_drive" for w in WHEELS)
JOINTS = STEER_JOINTS + DRIVE_JOINTS
