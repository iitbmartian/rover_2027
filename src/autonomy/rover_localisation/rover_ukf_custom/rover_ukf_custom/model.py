"""The motion model of the rover: 12 states, body velocities integrated into a world pose.

State: x y z, roll pitch yaw, vx vy vz (body frame), wroll wpitch wyaw (body rates). The speeds are
constant over a step, so the filter learns them from the wheels and the IMU. Plain numpy, no ROS.
"""

import numpy as np

STATE = (
    ["x", "y", "z", "roll", "pitch", "yaw"]
    + ["vx", "vy", "vz", "vroll", "vpitch", "vyaw"]
)  # fmt: skip
N = len(STATE)
ANGLES = (3, 4, 5)  # states that wrap at +-pi
PLANAR = (2, 3, 4, 8, 9, 10)  # z, roll, pitch, vz, vroll, vpitch: held at zero in two_d_mode
MIN_COS_PITCH = 1e-3  # the Euler rates are singular at +-90 degrees of pitch


def wrap(angle):
    """Angle in [-pi, pi), for a number or an array."""
    return (np.asarray(angle) + np.pi) % (2.0 * np.pi) - np.pi


def rotation(roll, pitch, yaw):
    """Body to world, yaw about z, then pitch about y, then roll about x."""
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def euler_rates(roll, pitch, rates):
    """The rates of roll, pitch and yaw from the body rates."""
    cos_pitch = np.cos(pitch)
    if abs(cos_pitch) < MIN_COS_PITCH:
        cos_pitch = np.copysign(MIN_COS_PITCH, cos_pitch)
    tan_pitch = np.sin(pitch) / cos_pitch
    sr, cr = np.sin(roll), np.cos(roll)
    e = np.array(
        [
            [1.0, sr * tan_pitch, cr * tan_pitch],
            [0.0, cr, -sr],
            [0.0, sr / cos_pitch, cr / cos_pitch],
        ]
    )
    return e @ np.asarray(rates)


def propagate(x, dt):
    """The state after dt seconds, angles not wrapped, so that it is smooth for the Jacobian."""
    out = np.array(x, dtype=float)
    out[0:3] += rotation(*x[3:6]) @ x[6:9] * dt
    out[3:6] += euler_rates(x[3], x[4], x[9:12]) * dt
    return out


def propagate_many(points, dt):
    """propagate() of every row at once, which for the sigma points is far cheaper than a loop."""
    out = np.array(points, dtype=float)
    roll, pitch, yaw = out[:, 3], out[:, 4], out[:, 5]
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    u, v, w = out[:, 6].copy(), out[:, 7].copy(), out[:, 8].copy()
    p, q, r = out[:, 9].copy(), out[:, 10].copy(), out[:, 11].copy()
    cos_pitch = np.where(np.abs(cp) < MIN_COS_PITCH, np.copysign(MIN_COS_PITCH, cp), cp)
    turn = (sr * q + cr * r) / cos_pitch
    rates = (p + sp * turn, cr * q - sr * r, turn)
    velocity = (
        cy * cp * u + (cy * sp * sr - sy * cr) * v + (cy * sp * cr + sy * sr) * w,
        sy * cp * u + (sy * sp * sr + cy * cr) * v + (sy * sp * cr - cy * sr) * w,
        -sp * u + cp * sr * v + cp * cr * w,
    )
    for i in range(3):
        out[:, i] += velocity[i] * dt
        out[:, 3 + i] += rates[i] * dt
    return out


def jacobian(x, dt, step=1e-6):
    """d propagate / d x, by central differences."""
    f = np.zeros((N, N))
    for i in range(N):
        up, down = np.array(x, dtype=float), np.array(x, dtype=float)
        up[i] += step
        down[i] -= step
        f[:, i] = (propagate(up, dt) - propagate(down, dt)) / (2.0 * step)
    return f


def rpy_from_quaternion(x, y, z, w):
    """Roll, pitch, yaw of a unit quaternion (ZYX)."""
    roll = np.arctan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2.0 * (w * y - z * x), -1.0, 1.0))
    yaw = np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return float(roll), float(pitch), float(yaw)


def quaternion_from_rpy(roll, pitch, yaw):
    """(x, y, z, w) of the rotation roll, pitch, yaw (ZYX)."""
    cr, sr = np.cos(roll / 2), np.sin(roll / 2)
    cp, sp = np.cos(pitch / 2), np.sin(pitch / 2)
    cy, sy = np.cos(yaw / 2), np.sin(yaw / 2)
    return (
        float(sr * cp * cy - cr * sp * sy),
        float(cr * sp * cy + sr * cp * sy),
        float(cr * cp * sy - sr * sp * cy),
        float(cr * cp * cy + sr * sp * sy),
    )
