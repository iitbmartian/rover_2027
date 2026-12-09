"""The files of this package.

Every value of a node comes from a YAML file, and every topic and service name from
config/names.yaml. Used by the nodes, the launch files and the tests.
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory

PACKAGE = "rover_drive_control"
# node name -> its parameter file in config/
NODE_FILES = {
    "swerve_kinematics": "steering.yaml",
    "wheel_controller": "loops.yaml",
    "wheel_odometry": "odometry.yaml",
    "model_joints": "model.yaml",
    "mobility_health": "health.yaml",
}


class PackageFiles:
    """The installed config files of this package, and the names behind the placeholders.

    Example:
        files = PackageFiles()
        Node(package=PACKAGE, executable="wheel_odometry",
             parameters=files.parameters("wheel_odometry"),
             remappings=files.remappings("wheel_odometry"))
    """

    def __init__(self, share=None):
        self._share = share or get_package_share_directory(PACKAGE)

    @staticmethod
    def source(node_name):
        """The file a node's values belong in, as an error message names it."""
        return f"config/{NODE_FILES.get(node_name, '<feature>.yaml')} of {PACKAGE}"

    def config(self, name):
        """Path of one file in config/."""
        return os.path.join(self._share, "config", name)

    def parameters(self, node):
        """The parameter files of a node, the shared rover limits first."""
        limits = os.path.join(
            get_package_share_directory("rover_description"), "config", "rover_limits.yaml"
        )
        return [limits, self.config(NODE_FILES[node])]

    def remappings(self, node, renames=()):
        """(placeholder, exact name) pairs of a node. renames: (exact, new) pairs of a machine."""
        path = self.config("names.yaml")
        with open(path, encoding="utf-8") as file:
            names = (yaml.safe_load(file) or {}).get(node)
        if not names or not all(names.values()):
            raise RuntimeError(f"names of {node} are unset: set them in {path}")
        renames = dict(renames)
        return [(placeholder, renames.get(name, name)) for placeholder, name in names.items()]

    def cli_args(self, node):
        """ROS arguments that start a node in this process with its files and names."""
        args = ["--ros-args"]
        for path in self.parameters(node):
            args += ["--params-file", path]
        for placeholder, name in self.remappings(node):
            args += ["-r", f"{placeholder}:={name}"]
        return args
