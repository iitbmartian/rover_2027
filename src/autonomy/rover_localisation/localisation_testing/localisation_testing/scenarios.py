"""What the simulator comparison runs: the worlds, the sensor setups, the drive and the limits.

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
WORLDS = ("empty_world", "marsyard")

SETTLE = 10.0  # s of standing still with all filters running, before the drive
# (steer mode, vx m/s, vy m/s, yaw rate rad/s, s of simulated time). The drive stays within 3 m of
# the start: the walls of empty_world are 4.5 m away, the rocks of marsyard begin at 3.5 m.
STOP = ("ackermann", 0.0, 0.0, 0.0, 2.0)
DRIVE = (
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
MIN_PATH = 10.0  # m, a drive shorter than this did not happen
MAX_AWAY = 3.5  # m from the start, further than this the drive left the clear ground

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


def drive_time():
    return sum(segment[4] for segment in DRIVE)


def segment_at(t):
    """The drive segment at t seconds into the drive, None once the drive is over."""
    for segment in DRIVE:
        if t < segment[4]:
            return segment
        t -= segment[4]
    return None


def problems(world, setup, result, limits=None):
    """Why a run fails, as a list of texts. result is what sim_compare.run returns."""
    limits = EKF_RMS_LIMIT if limits is None else limits
    found = []
    if result["path_length"] < MIN_PATH:
        found.append(f"the rover drove only {result['path_length']:.1f} m")
    if result["max_away"] > MAX_AWAY:
        found.append(f"the rover went {result['max_away']:.1f} m from the start")
    for name, errors in result["filters"].items():
        if errors is None:
            found.append(f"{name} gave no or too few estimates")
        elif not errors["finite"]:
            found.append(f"{name} gave a value that is not a number")
    ekf = result["filters"].get("ekf")
    limit = limits.get((world, setup))
    if limit is not None and ekf and ekf["finite"] and ekf["rms"] > limit:
        found.append(f"the position rms of ekf is {ekf['rms']:.2f} m, the limit is {limit} m")
    if SETUPS[setup].gps and result.get("gps") is None:
        found.append("there was no odometry/gps")
    return found


def table(world, setup, result):
    """The result of one run as text."""
    lines = [
        f"== {world} / {setup}: {result['path_length']:.1f} m driven, "
        f"at most {result['max_away']:.1f} m from the start",
        f"{'filter':14s}{'rms m':>8s}{'final m':>9s}{'max m':>8s}{'% path':>8s}"
        f"{'yaw rms':>9s}{'yaw end':>9s}{'msgs':>7s}",
    ]
    rows = dict(result["filters"])
    if result.get("gps") is not None:
        rows["(odometry/gps)"] = result["gps"]
    for name, e in rows.items():
        if e is None:
            lines.append(f"{name:14s} no estimate")
        elif not e["finite"] and "rms" not in e:
            lines.append(f"{name:14s} not a number")
        else:
            text = f"{name:14s}{e['rms']:8.3f}{e['final']:9.3f}{e['max']:8.3f}"
            percent = e.get("percent_of_path")
            text += f"{percent:8.1f}" if percent is not None else f"{'-':>8s}"
            if "yaw_rms_deg" in e:
                text += f"{e['yaw_rms_deg']:9.1f}{e['yaw_final_deg']:9.1f}"
            else:
                text += f"{'-':>9s}{'-':>9s}"
            lines.append(text + f"{e['messages']:7d}")
    return "\n".join(lines)
