"""The scripted drive of the quick comparison: the path and the true position.

The rover drives at one speed with all wheels steered alike, so its heading stays 0 and the true
position is the integral of the commanded velocity. No ROS here.
"""

import math

SPEED = 0.5  # m/s
SEGMENTS = (  # (duration in s, steer angle of all wheels in rad)
    (15.0, 0.0),
    (15.0, math.radians(25.0)),
    (15.0, 0.0),
    (15.0, -math.radians(25.0)),
)
# true wheel radius over the radius the wheel chain is told, per scenario
RADIUS_SCALE = {"clean": 1.0, "noisy": 1.0, "bias": 1.05}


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
