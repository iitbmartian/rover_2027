"""The body motion of one joint_states message. No ROS."""

from rover_drive_joints.joint_names import DRIVE_JOINTS, STEER_JOINTS
from rover_drive_kinematics.forward.body_fit import BodyFit


class BodyMotion:
    """Fits the body motion to the four wheels, or to nothing when a joint has no value.

    joint_states leaves out a drive joint that is not fresh. A fit that took three wheels, or a
    stale speed, would give a wrong motion, and the pose would integrate it. So a message without
    all eight values gives no motion: the pose does not advance, nothing is published, and the
    integrator picks up from its last time (a gap above max_integration_gap is not integrated).

    Example:
        motion = BodyMotion(geometry).of(positions, velocities)  # (vx, vy, wz) or None
    """

    def __init__(self, geometry):
        self._geometry = geometry

    def of(self, positions, velocities):
        """(vx, vy, wz) in m/s and rad/s, or None unless all four steering angles and all four
        drive speeds are in the message."""
        if not all(j in positions for j in STEER_JOINTS):
            return None
        if not all(j in velocities for j in DRIVE_JOINTS):
            return None
        return BodyFit.solve(
            self._geometry,
            [positions[j] for j in STEER_JOINTS],
            [velocities[j] for j in DRIVE_JOINTS],
        )
