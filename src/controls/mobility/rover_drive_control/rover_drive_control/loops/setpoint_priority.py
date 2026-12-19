"""Which wheels the Bench holds, and the setpoints the loops get from the two senders. No ROS.

swerve_kinematics sends the setpoints of every wheel. The Bench (tools/pi/bench) can ask single
wheels for an angle and a speed while it runs. A wheel named in a Bench message is the Bench's
until the Bench releases it, stops naming it, goes away, or the brake is engaged; meanwhile the
setpoints of swerve_kinematics for that wheel are dropped. After a brake press the Bench gets a
wheel back only once it stops naming it or asks it for zero speed, so a Bench that keeps sending
cannot take it again unnoticed.
"""

ZERO_SPEED = 1e-6  # rad/s; a Bench drive setpoint at or under this, either way, counts as a stop


class SetpointPriority:
    """The Bench's setpoints win over swerve_kinematics, wheel by wheel. Joints are <wheel>_steer
    (angle in position, rate in velocity) and <wheel>_drive (speed in velocity).

    Example:
        priority = SetpointPriority()
        priority.from_mobility(
            {"fl_steer": 0.0, "br_steer": 0.0}, {"fl_drive": 1.0, "br_drive": 1.0}
        )
        priority.from_bench({"br_steer": 0.3}, {"br_steer": 0.0, "br_drive": 0.5})
        position, velocity = priority.merged()  # fl from swerve_kinematics, br from the Bench
    """

    def __init__(self):
        self._mobility = ({}, {})
        self._bench = ({}, {})
        self.held = set()  # wheels the Bench owns now
        self.locked = set()  # wheels taken back by a brake press, until the Bench lets go

    @staticmethod
    def wheel(joint):
        """fl of fl_steer."""
        return joint.rsplit("_", 1)[0]

    def from_mobility(self, position, velocity):
        """The newest setpoints of swerve_kinematics, by joint."""
        self._mobility = (dict(position), dict(velocity))

    def from_bench(self, position, velocity):
        """The newest Bench setpoints, by joint. The wheels named are the Bench's; a wheel it no
        longer names goes back to swerve_kinematics."""
        named = {self.wheel(j) for j in (*position, *velocity)}
        self.locked = {w for w in self.locked if w in named and not self._zero(w, velocity)}
        self.held = named - self.locked
        self._bench = (self._of_held(position), self._of_held(velocity))

    def release(self):
        """Stop or STOP ALL of the Bench: every wheel goes back."""
        self.held, self.locked = set(), set()
        self._bench = ({}, {})

    def bench_gone(self):
        """The Bench no longer publishes: the same as a release."""
        self.release()

    def brake_engaged(self):
        """A brake press takes every Bench wheel back and locks it."""
        self.locked |= self.held
        self.held = set()
        self._bench = ({}, {})

    @property
    def active(self):
        """True while the Bench holds or is locked out of a wheel."""
        return bool(self.held or self.locked)

    def merged(self):
        """(position, velocity) for the loops: the Bench's wheels from the Bench, the rest from
        swerve_kinematics."""
        position = {j: v for j, v in self._mobility[0].items() if self.wheel(j) not in self.held}
        velocity = {j: v for j, v in self._mobility[1].items() if self.wheel(j) not in self.held}
        position.update(self._bench[0])
        velocity.update(self._bench[1])
        return position, velocity

    def _of_held(self, values):
        return {j: v for j, v in values.items() if self.wheel(j) in self.held}

    @staticmethod
    def _zero(wheel, velocity):
        speed = velocity.get(f"{wheel}_drive", 0.0)
        return abs(speed) <= ZERO_SPEED
