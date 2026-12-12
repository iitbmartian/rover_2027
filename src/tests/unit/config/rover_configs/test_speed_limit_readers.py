"""max_speed is 0.6 m/s in configs/mobility/limits.yaml and every reader stays at or below it:
the drive motors, the steering rate, Nav2's tuned speeds, the teleop's full stick and the solver.
Needs no ROS: the files are read as text."""

import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[5]
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))

from rover_configs import ConfigFiles  # noqa: E402

pytestmark = pytest.mark.unit

FILES = ConfigFiles(share=None)
NAV2 = REPO / "src/autonomy/rover_nav2/config"
WHEEL_RADIUS = 0.15  # m, rover_description/config/rover_kinematics.yaml
STEER_NO_LOAD = 1.63  # rad/s, docs/hardware/motors.md


def read(path):
    return yaml.safe_load(Path(path).read_text(encoding="utf-8"))


def limits():
    return read(FILES.path("mobility/limits.yaml"))["/**"]["ros__parameters"]


def drive_no_load_speed():
    motor = read(REPO / "src/description/rover_description/config/rover_motors.yaml")[
        "rover_motors"
    ]["drive_motor"]
    return motor["v_bus"] / (motor["ke"] * motor["gear_ratio"]) * WHEEL_RADIUS


def test_the_shared_limits_are_pinned():
    shared = limits()
    assert shared["max_speed"] == 0.6
    assert shared["max_yaw_rate"] == 1.0
    assert shared["max_spin_rate"] == pytest.approx(0.7854)


def test_full_stick_is_below_what_the_drive_motors_reach():
    assert limits()["max_speed"] <= drive_no_load_speed()
    assert limits()["max_speed"] >= 0.7 * drive_no_load_speed()  # rated load, about 0.64 m/s


def test_the_steering_setpoint_rate_stays_within_the_steering_axis():
    steering = read(FILES.path("mobility/nodes/steering.yaml"))["swerve_kinematics"]
    assert steering["ros__parameters"]["max_wheel_turn_rate"] <= STEER_NO_LOAD


@pytest.mark.parametrize("name", ["nav2_params.yaml", "nav2_params_sim.yaml"])
def test_nav2_linear_speeds_are_within_max_speed(name):
    params = read(NAV2 / name)
    top = limits()["max_speed"]
    follow = params["controller_server"]["ros__parameters"]["FollowPath"]
    for key in ("vx_max", "vx_min", "vy_max"):
        assert abs(follow[key]) <= top, key
    smoother = params["velocity_smoother"]["ros__parameters"]
    for key in ("max_velocity", "min_velocity"):
        assert all(abs(v) <= top for v in smoother[key][:2]), key


def test_the_real_nav2_file_stays_within_the_yaw_limit():
    params = read(NAV2 / "nav2_params.yaml")
    top = limits()["max_yaw_rate"]
    assert params["controller_server"]["ros__parameters"]["FollowPath"]["wz_max"] <= top
    smoother = params["velocity_smoother"]["ros__parameters"]
    assert all(abs(v[2]) <= top for v in (smoother["max_velocity"], smoother["min_velocity"]))


def test_teleop_scales_its_stick_from_the_shared_limit_alone():
    """The drive context sets no max_speed of its own: full stick is limits.yaml's value."""
    drive = read(REPO / "src/controls/teleop/rover_teleop/config/contexts/drive.yaml")
    for block in drive.values():
        assert "max_speed" not in (block.get("ros__parameters") or {})
