"""Whether what a run starts is built, before the simulator is. No ROS here.

A launch file that names an executable which was never installed only fails once Gazebo is up and
the filters start, minutes into a run. This looks for them first and names the package to build.
"""

import os

from ament_index_python.packages import PackageNotFoundError, get_package_prefix

BASE = "rover_localization_base"


def needed(use, wheel_inputs):
    """[(package, executable)] that the wheel chain of a run with the setup `use` starts."""
    out = [(BASE, "covariance_relay")]
    if "individual_wheels" in wheel_inputs:
        out += [(BASE, "steer_wheel_splitter"), (BASE, "steer_wheel_relay")]
    if use.noisy and "wheel_odometry" in wheel_inputs:
        out.append((BASE, "noisy_wheel_odometry.py"))
    if use.gps:
        out.append((BASE, "gps_relay"))
    return out


def missing(executables, prefix=get_package_prefix):
    """The (package, executable) of `executables` that are not installed. prefix(package) is the
    install folder of a package, which raises PackageNotFoundError for one that is not built."""
    out = []
    for package, executable in executables:
        try:
            path = os.path.join(prefix(package), "lib", package, executable)
        except PackageNotFoundError:
            out.append((package, executable))
            continue
        if not os.path.exists(path):
            out.append((package, executable))
    return out


def require(use, wheel_inputs, prefix=get_package_prefix):
    """RuntimeError naming what is not built, and the command that builds it."""
    absent = missing(needed(use, wheel_inputs), prefix)
    if absent:
        packages = sorted({package for package, _ in absent})
        names = ", ".join(f"{package}/{executable}" for package, executable in absent)
        raise RuntimeError(
            f"not built or not installed: {names}. Build {' '.join(packages)} with rover build"
        )
