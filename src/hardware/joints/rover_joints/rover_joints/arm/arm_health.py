"""What arm/joint_health says: one row for each joint."""

import math

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue


class ArmHealth:
    """Publishes a DiagnosticArray with a row for each joint, named as in the URDF.

    The keys of a row: mode (rest, starting, velocity, position or fault), reason, zero (true or
    false), position and velocity (rad, rad/s), lower and upper (rad, its limits), turns (of the
    encoder), age (s since its last reading), axis_state and axis_error (of the ODrive). arm_ik and
    arm_joint_control read the mode.

    Example:
        health = ArmHealth(node)
        health.publish({"elbow_pitch_joint": arm_joint}, now)
    """

    def __init__(self, node):
        self._node = node
        self._publisher = node.create_publisher(DiagnosticArray, "arm/joint_health", 10)

    def publish(self, joints, problems, now):
        """joints: {URDF name: ArmJoint}. problems: {URDF name: why its axis cannot be used}."""
        array = DiagnosticArray()
        array.header.stamp = self._node.get_clock().now().to_msg()
        array.status = [self._row(n, j, problems.get(n, ""), now) for n, j in joints.items()]
        self._publisher.publish(array)

    @staticmethod
    def _row(name, joint, problem, now):
        report, age = joint.axis.report, now - joint.reading.stamp
        reason = problem or joint.reason or ("" if joint.zero.known else "no zero")
        if problem or joint.mode == "fault":
            level = DiagnosticStatus.ERROR
        else:
            level = DiagnosticStatus.WARN if reason else DiagnosticStatus.OK
        values = {
            "mode": joint.mode,
            "reason": reason,
            "zero": str(joint.zero.known).lower(),
            "position": f"{joint.angle:.5f}",
            "velocity": f"{joint.velocity:.5f}",
            "lower": f"{joint.rules.lower:.5f}",
            "upper": f"{joint.rules.upper:.5f}",
            "turns": f"{joint.reading.turns:.4f}",
            "age": f"{age:.3f}" if math.isfinite(age) else "nan",
            "axis_state": str(report.state),
            "axis_error": str(report.error),
        }
        return DiagnosticStatus(
            name=name,
            hardware_id="arm",
            level=level,
            message=reason or joint.mode,
            values=[KeyValue(key=k, value=v) for k, v in values.items()],
        )
