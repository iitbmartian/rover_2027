"""The error of an estimate against the true path. No ROS.

A path is rows of (time, x, y, yaw), times in s. Estimate and truth are each expressed in the frame
of their own pose at the start of the drive, so a filter is judged on how it follows the motion from
there. The truth is interpolated to the time of each estimate.
"""

import math

import numpy as np

MIN_MESSAGES = 10


def wrap(angle):
    return np.arctan2(np.sin(angle), np.cos(angle))


def pose_at(path, t):
    """(x, y, yaw) of a path at time t, held at its ends."""
    yaw = np.unwrap(path[:, 3])
    return (
        np.interp(t, path[:, 0], path[:, 1]),
        np.interp(t, path[:, 0], path[:, 2]),
        np.interp(t, path[:, 0], yaw),
    )


def in_frame_at(path, t):
    """The whole path in the frame of its pose at time t."""
    path = np.asarray(path, dtype=float)
    x0, y0, yaw0 = pose_at(path, t)
    c, s = math.cos(yaw0), math.sin(yaw0)
    dx, dy = path[:, 1] - x0, path[:, 2] - y0
    return np.column_stack((path[:, 0], c * dx + s * dy, -s * dx + c * dy, wrap(path[:, 3] - yaw0)))


def relative(path, start):
    """The path from time `start` on, in the frame of its pose at that time."""
    moved = in_frame_at(path, start)
    return moved[moved[:, 0] >= start]


def travelled(path):
    """(length of the path, its largest distance from where it began), m."""
    path = np.asarray(path, dtype=float)
    if len(path) < 2:
        return 0.0, 0.0
    steps = np.hypot(np.diff(path[:, 1]), np.diff(path[:, 2]))
    away = np.hypot(path[:, 1] - path[0, 1], path[:, 2] - path[0, 2])
    return float(steps.sum()), float(away.max())


def errors(estimate, truth, start, yaw=True):
    """The errors of an estimate from time `start` on.

    None with fewer than MIN_MESSAGES estimates. {"finite": False} if any value of the estimate is
    not a number, which no statistic may hide. yaw=False for a source of positions only.
    """
    estimate = np.asarray(estimate, dtype=float).reshape(-1, 4)
    truth = np.asarray(truth, dtype=float).reshape(-1, 4)
    if len(truth) < 2 or int(np.sum(estimate[:, 0] >= start)) < MIN_MESSAGES:
        return None
    if not np.all(np.isfinite(estimate)):
        return {"finite": False, "messages": len(estimate)}
    estimate, truth = relative(estimate, start), relative(truth, start)
    x, y, heading = pose_at(truth, estimate[:, 0])
    position = np.hypot(estimate[:, 1] - x, estimate[:, 2] - y)
    length, _ = travelled(truth)
    result = {
        "finite": True,
        "messages": len(estimate),
        "rms": float(np.sqrt(np.mean(position**2))),
        "final": float(position[-1]),
        "max": float(position.max()),
        "percent_of_path": float(100.0 * position[-1] / length) if length > 0 else None,
    }
    if yaw:
        angle = np.degrees(np.abs(wrap(estimate[:, 3] - heading)))
        result["yaw_rms_deg"] = float(np.sqrt(np.mean(angle**2)))
        result["yaw_final_deg"] = float(angle[-1])
    return result


def series(path, start, step=0.1):
    """A path in the frame of its start from then on, thinned to one row per `step` s, as lists.

    Values that are not numbers become None, so that the result is plain JSON.
    """
    path = np.asarray(path, dtype=float).reshape(-1, 4)
    if len(path) < 2 or not np.any(path[:, 0] >= start):
        return []
    good = path[np.all(np.isfinite(path), axis=1)]
    if len(good) < 2 or good[0, 0] > start + 1.0:
        return []
    rows, last = [], -np.inf
    for row in relative(good, start):
        if row[0] - last >= step:
            rows.append([round(float(row[0] - start), 3), *(round(float(v), 4) for v in row[1:])])
            last = row[0]
    return rows


def speed_rms(speeds, truth, start):
    """The rms difference of the speed of an estimate and the true one from `start` on, m/s.

    speeds and truth: rows of (time, speed). None with too few values.
    """
    speeds = np.asarray(speeds, dtype=float).reshape(-1, 2)
    truth = np.asarray(truth, dtype=float).reshape(-1, 2)
    speeds = speeds[(speeds[:, 0] >= start) & np.isfinite(speeds[:, 1])]
    if len(speeds) < MIN_MESSAGES or len(truth) < 2:
        return None
    difference = speeds[:, 1] - np.interp(speeds[:, 0], truth[:, 0], truth[:, 1])
    return float(np.sqrt(np.mean(difference**2)))


def first_not_finite(path, start):
    """Seconds after `start` of the first row with a value that is not a number, or None."""
    for row in path:
        if not all(math.isfinite(v) for v in row):
            return max(0.0, float(row[0]) - start) if math.isfinite(row[0]) else 0.0
    return None


def position_errors(positions, truth, still_until, start):
    """The errors of a position source, such as odometry/gps, from time `start` on.

    positions: rows of (time, x, y) in the filters' odom frame, whose x axis is the heading of the
    rover at the start, so the truth is turned into that frame. origin_offset is how far the source
    is from the truth on average while the rover stood still, before `still_until`: the error of
    its origin, which is part of the other errors too.
    """
    positions = np.asarray(positions, dtype=float).reshape(-1, 3)
    truth = np.asarray(truth, dtype=float).reshape(-1, 4)
    still = positions[positions[:, 0] < still_until]
    moving = positions[positions[:, 0] >= start]
    if len(truth) < 2 or not len(still) or len(moving) < MIN_MESSAGES:
        return None
    truth = in_frame_at(truth, start)
    x, y, _ = pose_at(truth, still[:, 0])
    off_x, off_y = np.mean(still[:, 1] - x), np.mean(still[:, 2] - y)
    x, y, _ = pose_at(truth, moving[:, 0])
    error = np.hypot(moving[:, 1] - x, moving[:, 2] - y)
    return {
        "finite": bool(np.all(np.isfinite(error))),
        "messages": len(moving),
        "rms": float(np.sqrt(np.mean(error**2))),
        "final": float(error[-1]),
        "max": float(error.max()),
        "origin_offset": float(math.hypot(off_x, off_y)),
    }


def noise_measured(fixes, gyro):
    """The standard deviations of what the sensors gave while the rover stood still.

    fixes: rows of (latitude, longitude, altitude), gyro: the yaw rates in rad/s. A value is None
    with fewer than MIN_MESSAGES rows.
    """
    out = {"gps_horizontal_m": None, "gps_vertical_m": None, "imu_gyro_rad_s": None}
    if len(fixes) >= MIN_MESSAGES:
        fixes = np.asarray(fixes, dtype=float)
        degree = 111320.0  # m of a degree of latitude, as the simulator model converts
        north = fixes[:, 0] * degree
        east = fixes[:, 1] * degree * math.cos(math.radians(float(fixes[0, 0])))
        out["gps_horizontal_m"] = float(math.sqrt((north.var(ddof=1) + east.var(ddof=1)) / 2))
        out["gps_vertical_m"] = float(fixes[:, 2].std(ddof=1))
    if len(gyro) >= MIN_MESSAGES:
        out["imu_gyro_rad_s"] = float(np.std(gyro, ddof=1))
    return out
