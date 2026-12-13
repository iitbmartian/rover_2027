"""What the simulator comparison runs: the worlds, the sensor setups, the drives and the limits.

No ROS here.
"""

from typing import NamedTuple


class Setup(NamedTuple):
    imu: bool
    gps: bool
    noisy: bool  # the test noise of the wheel chain on every wheel speed


SETUPS = {
    "wheels": Setup(imu=False, gps=False, noisy=False),
    "wheels_imu": Setup(imu=True, gps=False, noisy=False),
    "wheels_imu_gps": Setup(imu=True, gps=True, noisy=False),
    "noisy_wheels": Setup(imu=False, gps=False, noisy=True),
    "noisy_wheels_imu": Setup(imu=True, gps=False, noisy=True),
    "noisy_wheels_imu_gps": Setup(imu=True, gps=True, noisy=True),
}
WORLDS = ("empty_world", "flat", "marsyard", "ledge", "bars")
UNITY_WORLDS = ("mars_1",)  # the scene of the Unity project

SETTLE = 10.0  # s of standing still with all filters running, before the drive
# A segment is (steer mode, vx m/s, vy m/s, yaw rate rad/s, s of simulated time).
STOP = ("ackermann", 0.0, 0.0, 0.0, 2.0)
# Loops within 3 m of the start: the walls of empty_world are 4.5 m away, the rocks of marsyard
# begin at 3.5 m.
LOOPS = (
    ("ackermann", 0.4, 0.0, 0.0, 5.0),  # forward 2 m
    STOP,
    ("ackermann", -0.4, 0.0, 0.0, 5.0),  # and back
    STOP,
    ("ackermann", 0.4, 0.0, 0.4, 15.7),  # a full circle of 1 m radius to the left
    STOP,
    ("ackermann", 0.4, 0.0, -0.4, 15.7),  # and one to the right
    STOP,
    ("crab", 0.25, 0.25, 0.0, 6.0),  # diagonally out, heading unchanged
    STOP,
    ("crab", -0.25, -0.25, 0.0, 6.0),  # and back
    STOP,
    ("spot", 0.0, 0.0, 0.5, 8.0),  # turn on the spot
    ("spot", 0.0, 0.0, 0.0, 3.0),
)
# Straight over the obstacles of ledge and bars, which begin 1 to 3 m ahead, and back, twice.
OVER = (
    ("ackermann", 0.4, 0.0, 0.0, 10.0),  # forward 4 m
    STOP,
    ("ackermann", -0.4, 0.0, 0.0, 10.0),  # and back
    STOP,
) * 2


class Drive(NamedTuple):
    segments: tuple
    min_path: float  # m, a drive shorter than this did not happen
    max_away: float  # m from the start, further than this the drive left the intended ground


DRIVES = {
    "empty_world": Drive(LOOPS, 10.0, 3.5),
    "flat": Drive(LOOPS, 10.0, 3.5),
    "marsyard": Drive(LOOPS, 10.0, 3.5),
    "ledge": Drive(OVER, 10.0, 5.0),
    "bars": Drive(OVER, 10.0, 5.0),
    "mars_1": Drive(LOOPS, 10.0, 3.5),  # Unity: start where the scene is clear for 3 m around
}

# The loose limit on the position rms of the EKF in m, per (world, setup). About three times the
# first measured values. The other filters are reported, not limited.
EKF_RMS_LIMIT = {
    ("empty_world", "wheels"): 1.7,
    ("empty_world", "wheels_imu"): 0.5,
    ("empty_world", "wheels_imu_gps"): 0.8,
    ("empty_world", "noisy_wheels"): 2.7,
    ("empty_world", "noisy_wheels_imu"): 2.3,
    ("empty_world", "noisy_wheels_imu_gps"): 0.8,
    ("marsyard", "wheels"): 1.7,
    ("marsyard", "wheels_imu"): 0.5,
    ("marsyard", "wheels_imu_gps"): 0.8,
    ("marsyard", "noisy_wheels"): 2.5,
    ("marsyard", "noisy_wheels_imu"): 2.2,
    ("marsyard", "noisy_wheels_imu_gps"): 1.2,
}


def drive_time(world):
    return sum(segment[4] for segment in DRIVES[world].segments)


def segment_at(world, t):
    """The drive segment at t seconds into the drive of a world, None once it is over."""
    for segment in DRIVES[world].segments:
        if t < segment[4]:
            return segment
        t -= segment[4]
    return None


def problems(world, setup, result, limits=None):
    """Why a run fails, as a list of texts. result is what sim_compare.run returns."""
    limits = EKF_RMS_LIMIT if limits is None else limits
    found = []
    drive = DRIVES[world]
    if result["path_length"] < drive.min_path:
        found.append(f"the rover drove only {result['path_length']:.1f} m")
    if result["max_away"] > drive.max_away:
        found.append(f"the rover went {result['max_away']:.1f} m from the start")
    for name, errors in result["filters"].items():
        if errors is None:
            found.append(f"{name} gave no or too few estimates")
        elif not errors["finite"]:
            found.append(f"{name} gave a value that is not a number")
    # with two wheel inputs the limit, set on individual wheels, goes to that copy
    ekf = result["filters"].get("ekf") or result["filters"].get("ekf_individual_wheels")
    limit = limits.get((world, setup))
    if limit is not None and ekf and ekf["finite"] and ekf["rms"] > limit:
        found.append(f"the position rms of ekf is {ekf['rms']:.2f} m, the limit is {limit} m")
    if SETUPS[setup].gps and result.get("gps") is None:
        found.append("there was no odometry/gps")
    return found


COLUMNS = (  # (heading, key, width, decimals)
    ("rms m", "rms", 8, 3),
    ("final m", "final", 9, 3),
    ("max m", "max", 8, 3),
    ("% path", "percent_of_path", 8, 1),
    ("yaw deg", "yaw_rms_deg", 9, 1),
    ("speed m/s", "speed_rms", 11, 3),
    ("cpu %", "cpu_percent", 7, 1),
    ("MB", "memory_mb", 6, 0),
    ("Hz", "rate_hz", 6, 1),
)


def table(world, setup, result):
    """The result of one run as text."""
    lines = [
        f"== {world} / {setup}: {result['path_length']:.1f} m driven, "
        f"at most {result['max_away']:.1f} m from the start",
        f"{'filter':16s}" + "".join(f"{title:>{width}s}" for title, _, width, _ in COLUMNS),
    ]
    rows = dict(result["filters"])
    if result.get("gps") is not None:
        rows["(odometry/gps)"] = result["gps"]
    for name, e in rows.items():
        if e is None:
            lines.append(f"{name:16s} no estimate")
        elif not e["finite"] and "rms" not in e:
            lines.append(f"{name:16s} not a number")
        else:
            text = f"{name:16s}"
            for _, key, width, decimals in COLUMNS:
                value = e.get(key)
                text += f"{'-':>{width}s}" if value is None else f"{value:{width}.{decimals}f}"
            lines.append(text)
    if result.get("gps") is not None:
        offset = result["gps"]["origin_offset"]
        lines.append(f"origin of odometry/gps off the truth by {offset:.3f} m")
    return "\n".join(lines)
