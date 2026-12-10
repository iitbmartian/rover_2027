"""The 2-DOF reference of one loop: the path the feedforward alone is expected to follow."""

from collections import deque

from rover_drive_kinematics.angles.wrap import Angles


class ReferenceFilter:
    """The setpoint delayed by ref_delay, then through a first order lag of ref_tau.

    P and I act on (reference - measurement), so the integrator does not wind up on the lag of
    every setpoint ramp. Off (both 0) the loop uses the setpoint itself. The auto tuner sets the
    two from the identified delay and lag.

    Example:
        ref = ReferenceFilter()
        ref.step(1.0, 0.01, PidGains(ref_tau=0.1))  # moves from the first setpoint towards 1.0
    """

    def __init__(self):
        self.reset()

    def reset(self):
        self._delayed = None  # setpoints waiting out ref_delay, None until the first one
        self.value = 0.0

    @staticmethod
    def active(gains):
        return gains.ref_delay > 0.0 or gains.ref_tau > 0.0

    def step(self, setpoint, dt, gains):
        """The reference after one step of dt with this setpoint."""
        steps = int(round(gains.ref_delay / dt))
        if self._delayed is None:
            self._delayed = deque([setpoint] * (steps + 1))
            self.value = setpoint
        self._delayed.append(setpoint)
        while len(self._delayed) > steps + 1:
            self._delayed.popleft()
        delayed = self._delayed[0]
        if gains.ref_tau > 0.0:
            change = delayed - self.value
            if gains.angular:
                change = Angles.wrap(change)
            self.value += dt / (gains.ref_tau + dt) * change
        else:
            self.value = delayed
        return self.value
