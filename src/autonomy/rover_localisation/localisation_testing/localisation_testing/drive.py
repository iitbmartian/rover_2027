"""The scripted drive that compares the filters: the path, the true position and the errors.

The rover drives at one speed with all wheels steered alike, so its heading stays 0 and the true
position is the integral of the commanded velocity. No ROS here.
"""

import math

import numpy as np

SPEED = 0.5  # m/s
SEGMENTS = (  # (duration in s, steer angle of all wheels in rad)
    (15.0, 0.0),
    (15.0, math.radians(25.0)),
    (15.0, 0.0),
    (15.0, -math.radians(25.0)),
)
# true wheel radius over the radius the wheel chain is told, per scenario
RADIUS_SCALE = {"clean": 1.0, "noisy": 1.0, "bias": 1.05}
SERIES_POINTS = 13


def steer_at(t, segments=SEGMENTS):
    """The steer angle at t seconds into the drive, None once the drive is over."""
    for duration, angle in segments:
        if t < duration:
            return angle
        t -= duration
    return None


def advance(position, angle, dt, speed=SPEED):
    """The true (x, y) after dt seconds at `speed` with the wheels at `angle`."""
    return (
        position[0] + dt * speed * math.cos(angle),
        position[1] + dt * speed * math.sin(angle),
    )


def errors(rows, track):
    """The position error of one filter against the truth, or None with too few messages.

    rows: (time, x, y) of the filter's messages since the drive started. track: (time, x, y) of the
    truth. The filter's first position is taken as its start. The truth is interpolated to the time
    of each message, so a filter with fewer messages is not favoured.
    """
    rows, track = np.asarray(rows, dtype=float), np.asarray(track, dtype=float)
    if len(rows) < 10 or len(track) < 2:
        return None
    t = rows[:, 0]
    dx = rows[:, 1] - rows[0, 1] - np.interp(t, track[:, 0], track[:, 1])
    dy = rows[:, 2] - rows[0, 2] - np.interp(t, track[:, 0], track[:, 2])
    error = np.hypot(dx, dy)
    picks = np.linspace(0, len(rows) - 1, SERIES_POINTS).astype(int)
    return {
        "messages": len(rows),
        "rms": float(np.sqrt(np.mean(error**2))),
        "final": float(error[-1]),
        "max": float(error.max()),
        "series": [(round(float(t[i]), 1), round(float(error[i]), 3)) for i in picks],
    }
