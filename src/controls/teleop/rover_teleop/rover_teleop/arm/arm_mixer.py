import math
from dataclasses import dataclass

from rover_teleop.shaping.slew_limiter import SlewLimiter


@dataclass(frozen=True)
class ArmJoint:
    """One thing the operator moves on the arm, and the message field that carries it.

    Example:
        >>> ArmJoint("elbow", "joint_topic", "vel2").position
        False
    """

    name: str  # the operator's word, also in the names of its axis and top value
    topic: str  # the key in config/names.yaml of the command topic
    field: str  # the float field of the message
    position: bool = False  # the deflection moves a position, which stays when it is let go


class ArmMixer:
    """Turns the deflection of each joint into the values of each arm command message.

    A deflection is in [-1, 1] and a top value is what a full deflection means, already scaled.
    A velocity joint sends the ramped deflection times its top. A position joint adds that to its
    position each step and keeps it in [-1, 1], and starts at 0. A ramp of 0 means no limit.

    Example:
        >>> shoulder = ArmJoint("shoulder", "joint_topic", "vel1")
        >>> elbow = ArmJoint("elbow", "joint_topic", "vel2")
        >>> mixer = ArmMixer((shoulder, elbow), ramp=0.0, stop_ramp=0.0)
        >>> mixer.fields()
        {'joint_topic': ('vel1', 'vel2')}
        >>> mixer.step({"shoulder": 1.0}, {"shoulder": 0.1, "elbow": 0.1}, dt=0.02)
        {'joint_topic': (0.1, 0.0)}
    """

    def __init__(self, joints, ramp, stop_ramp):
        self._joints = tuple(joints)
        self._stop_ramp = stop_ramp  # 1/s of full deflection, when braking
        self._limiters = {j.name: SlewLimiter(ramp, ramp) for j in self._joints}
        self._positions = {j.name: 0.0 for j in self._joints if j.position}

    def fields(self):
        """{topic: the message fields in the order `step` returns their values}."""
        fields = {}
        for joint in self._joints:
            fields[joint.topic] = (*fields.get(joint.topic, ()), joint.field)
        return fields

    def step(self, deflections, tops, dt, braking=False):
        """{topic: values} after dt seconds. A joint missing from `deflections` is not deflected.

        With `braking`, the ramps down use the stop ramp: the dead man let go, or the input lost.
        """
        brake = self._stop_ramp if braking else None
        values = {}
        for joint in self._joints:
            wanted = deflections.get(joint.name, 0.0)
            wanted = max(-1.0, min(1.0, wanted)) if math.isfinite(wanted) else 0.0
            ramped = self._limiters[joint.name].step(wanted, dt, brake)
            values.setdefault(joint.topic, []).append(self._value(joint, ramped, tops, dt))
        return {topic: tuple(found) for topic, found in values.items()}

    def moving(self, values):
        """Whether any velocity in `values`, as `step` returned them, is not zero."""
        taken = dict.fromkeys(self.fields(), 0)
        for joint in self._joints:
            found = values[joint.topic][taken[joint.topic]]
            taken[joint.topic] += 1
            if found and not joint.position:
                return True
        return False

    def reset(self):
        """Stop every ramp at zero. A position stays where it is."""
        for limiter in self._limiters.values():
            limiter.reset()

    def _value(self, joint, deflection, tops, dt):
        if not joint.position:
            return deflection * tops[joint.name]
        moved = self._positions[joint.name] + deflection * tops[joint.name] * dt
        self._positions[joint.name] = max(-1.0, min(1.0, moved))
        return self._positions[joint.name]
