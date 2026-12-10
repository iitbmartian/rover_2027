"""The ground the rover has just crossed: the only ground it may back over without seeing it."""

import math


class DrivenPath:
    """Net wheel travel (rad, mean over the drive wheels) along the present drive command, reset
    whenever the command is about zero. Rolling back under the command counts negative.

    Example:
        path = DrivenPath()
        path.track(setpoints, velocities, drives, move_min, dt)
        path.last  # {"driven": rad, "dirs": {drive: -1..1}, "steer": {steer joint: rad}} or None
    """

    def __init__(self):
        self.driven = 0.0
        self.last = None  # the last motion

    def track(self, setpoints, velocities, drives, move_min, dt):
        """move_min {drive: rad/s}: a setpoint at least this large counts as moving."""
        n, acc, moving = 0, 0.0, False
        for j in drives:
            c = setpoints.get(j, 0.0)
            if abs(c) >= move_min[j]:
                moving = True
            if j in velocities and c != 0.0:
                acc += math.copysign(1.0, c) * velocities[j]
                n += 1
        self.driven = self.driven + acc / n * dt if (moving and n) else 0.0
        if moving:
            big = max(abs(setpoints.get(j, 0.0)) for j in drives)
            self.last = dict(
                driven=self.driven,
                dirs={j: setpoints.get(j, 0.0) / big for j in drives},
                steer={j: v for j, v in setpoints.items() if j.endswith("_steer")},
            )

    def used(self, travel):
        """A retrace used this much of the path: a second alarm must not retrace it again."""
        if self.last is not None:
            self.last["driven"] = max(0.0, self.last["driven"] - travel)
