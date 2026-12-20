"""What arm_joints says about the shoulder and the elbow: angles, modes and limits."""

import math
from dataclasses import dataclass

from diagnostic_msgs.msg import DiagnosticArray
from sensor_msgs.msg import JointState

NAMES = {"shoulder": "shoulder_pitch_joint", "elbow": "elbow_pitch_joint"}  # as in the URDF


@dataclass(frozen=True)
class JointStatus:
    """One joint as a run sees it.

    Example:
        JointStatus(angle=0.3, velocity=0.0, mode="rest").fault    # False
    """

    angle: float = math.nan  # rad, NaN without a zero or without new data
    velocity: float = math.nan  # rad/s
    mode: str = ""  # rest, starting, velocity, position or fault; empty: not heard
    reason: str = ""  # why the joint does not do what it was told
    lower: float = -math.inf  # rad, the limits of arm_joints
    upper: float = math.inf

    @property
    def fault(self):
        """True while arm_joints holds the joint back until a zero command."""
        return self.mode == "fault"


class JointView:
    """Listens to arm/joint_states and arm/joint_health for a node.

    Example:
        view = JointView(node)
        view.status("elbow", timeout=0.5).angle
    """

    def __init__(self, node):
        self._clock = node.get_clock()
        self._states, self._rows = {}, {}  # URDF name -> (values, s when they came)
        node.create_subscription(JointState, "joint_states", self._on_states, 10)
        node.create_subscription(DiagnosticArray, "joint_health", self._on_health, 10)

    def _now(self):
        return self._clock.now().nanoseconds * 1e-9

    def _on_states(self, msg):
        now = self._now()
        for name, angle, velocity in zip(msg.name, msg.position, msg.velocity, strict=False):
            self._states[name] = ((angle, velocity), now)

    def _on_health(self, msg):
        now = self._now()
        for row in msg.status:
            self._rows[row.name] = ({v.key: v.value for v in row.values}, now)

    def status(self, joint, timeout):
        """The JointStatus of shoulder or elbow; what is older than timeout s counts as not
        heard."""
        now = self._now()
        name = NAMES.get(joint, joint)
        (angle, velocity), came = self._states.get(name, ((math.nan, math.nan), -math.inf))
        row, heard = self._rows.get(name, ({}, -math.inf))
        if now - came > timeout:
            angle, velocity = math.nan, math.nan
        if now - heard > timeout:
            return JointStatus(angle, velocity)
        return JointStatus(
            angle,
            velocity,
            row.get("mode", ""),
            row.get("reason", ""),
            float(row.get("lower", "-inf")),
            float(row.get("upper", "inf")),
        )
