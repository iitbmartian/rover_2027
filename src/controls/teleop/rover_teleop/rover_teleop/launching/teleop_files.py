"""The parameter files of the operator input nodes, for the launch files that start them."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory

# in the order a later file wins; the device files are added after these
CONFIG = ("names.yaml", "operator.yaml", "contexts/drive.yaml", "contexts/arm.yaml")
DEVICES = {"xbox": "devices/xbox.yaml", "keyboard": "devices/keyboard.yaml"}


class TeleopFiles:
    """The installed files an input node loads: the rover's limits, the teleop files, a device.

    `device` is "xbox" or "keyboard" for the files of that device alone, and None for both, which
    is what a caller that starts several front ends passes.

    Example:
        >>> TeleopFiles("xbox").list(["/a/target.yaml"])  # doctest: +SKIP
        ['.../rover_limits.yaml', '.../names.yaml', ..., '.../xbox.yaml', '/a/target.yaml']
        >>> TeleopFiles("keyboard").cli_args()  # doctest: +SKIP
        ['--ros-args', '--params-file', '.../rover_limits.yaml', ...]
    """

    def __init__(self, device=None):
        if device is not None and device not in DEVICES:
            raise ValueError(f"unknown input device {device}, use one of {sorted(DEVICES)}")
        self._devices = [DEVICES[device]] if device else list(DEVICES.values())

    def list(self, extra=()):
        """The shared limits, the teleop files, the device files, then `extra`."""
        teleop = Path(get_package_share_directory("rover_teleop")) / "config"
        limits = Path(get_package_share_directory("rover_description")) / "config"
        files = [
            limits / "rover_limits.yaml",
            *(teleop / name for name in (*CONFIG, *self._devices)),
        ]
        return [*(str(f) for f in files), *extra]

    def cli_args(self, extra=()):
        """ROS arguments that load `list(extra)`, for a node started in this process."""
        args = ["--ros-args"]
        for path in self.list(extra):
            args += ["--params-file", path]
        return args
