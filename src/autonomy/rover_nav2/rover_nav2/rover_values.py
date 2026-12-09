"""The rover values Nav2's settings take from rover_description, for the launch file to fill in."""

import atexit
import contextlib
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from rover_node_kit.values.rover_values import RoverValues


def _read(name):
    path = os.path.join(get_package_share_directory("rover_description"), "config", name)
    with open(path) as f:
        return yaml.safe_load(f)


def footprint_polygon(length, width):
    x, y = length / 2, width / 2
    return str([[x, y], [x, -y], [-x, -y], [-x, y]])


def limits(override=""):
    """The rover's limits, tightened by what a target's settings file sets."""
    values = RoverValues.limits()
    if override:
        with open(override) as f:
            blocks = yaml.safe_load(f) or {}
        # only what limits the driving: a teleop block must not slow navigation
        for node in ("/**", "swerve_kinematics"):
            for name, value in ((blocks.get(node) or {}).get("ros__parameters") or {}).items():
                if name in values:
                    tighter = max if name.startswith("min_") else min
                    values[name] = tighter(values[name], value)
    return values


def capped(params, rover):
    """Nav2 settings with no speed above the rover's. Slower tuned speeds stay as they are."""
    speed, yaw = rover["max_speed"], rover["max_yaw_rate"]
    spin = min(yaw, rover["max_spin_rate"])  # the behaviors turn in place

    def parameters(node):
        # a custom params_file may leave a server out
        return (params.get(node) or {}).get("ros__parameters") or {}

    def cap(block, name, limit):
        if name not in block:
            return
        if isinstance(block[name], list):  # [x, y, yaw]
            bounds = (speed, speed, yaw)
            block[name] = [max(-b, min(b, v)) for v, b in zip(block[name], bounds, strict=True)]
        else:
            block[name] = max(-limit, min(limit, block[name]))

    follow = parameters("controller_server").get("FollowPath") or {}
    for name in ("vx_max", "vx_min", "vy_max"):
        cap(follow, name, speed)
    cap(follow, "wz_max", yaw)
    smoother = parameters("velocity_smoother")
    cap(smoother, "max_velocity", None)
    cap(smoother, "min_velocity", None)
    behavior = parameters("behavior_server")
    for name in ("max_rotational_vel", "min_rotational_vel"):
        cap(behavior, name, spin)
    return params


def _remove(path):
    with contextlib.suppress(OSError):
        os.remove(path)


def capped_file(path, override=""):
    """A copy of the Nav2 parameter file with its speeds capped."""
    with open(path) as f:
        params = capped(yaml.safe_load(f), limits(override))
    with tempfile.NamedTemporaryFile("w", prefix="nav2_", suffix=".yaml", delete=False) as f:
        yaml.safe_dump(params, f, sort_keys=False)
    atexit.register(_remove, f.name)  # no temp file is left behind when the launch ends
    return f.name


def rewrites(override=""):
    """{parameter name: value} to write into a Nav2 parameter file."""
    turn_radius = str(limits(override)["min_turn_radius"])
    footprint = _read("rover_footprint.yaml")["footprint"]
    return {
        "footprint": footprint_polygon(footprint["length"], footprint["width"]),
        "min_turning_r": turn_radius,  # MPPI
        "minimum_turning_radius": turn_radius,  # Smac
    }
