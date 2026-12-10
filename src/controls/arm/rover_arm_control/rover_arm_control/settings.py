"""The files of this package.

Every value of an arm node comes from a YAML file below configs/ (found through ConfigFiles of
rover_configs), and every topic and service name from config/names.yaml of this package. Used by
the nodes, the launch file and the tests.
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from rover_configs import ConfigFiles

PACKAGE = "rover_arm_control"
# the arm limits, below configs/
LIMITS_FILE = "arm/limits.yaml"
# the one owner of estop_timeout, below configs/
ESTOP_FILE = "mobility/estop_timeout.yaml"
# the joint mode settings, below configs/
JOINT_FILE = "arm/nodes/joint.yaml"
# node name -> its parameter files below configs/, in the order they load
NODE_FILES = {
    "arm_mode": ("arm/modes.yaml",),
    "arm_joint_control": (LIMITS_FILE, ESTOP_FILE, JOINT_FILE),
    "arm_ik": (),
}


class PackageFiles:
    """The parameter files of the arm nodes, and the names behind their placeholders.

    Example:
        files = PackageFiles()
        Node(package=PACKAGE, executable="arm_mode",
             parameters=files.parameters("arm_mode"),
             remappings=files.remappings("arm_mode"))
    """

    def __init__(self, share=None, configs=None):
        self._share = share or get_package_share_directory(PACKAGE)
        self._configs = configs or ConfigFiles()

    def parameters(self, node):
        """The parameter files of a node, as strings, in the order they load."""
        return [str(self._configs.path(name)) for name in NODE_FILES[node]]

    def remappings(self, node, renames=()):
        """(placeholder, exact name) pairs of a node. renames: (exact, new) pairs of a machine."""
        path = os.path.join(self._share, "config", "names.yaml")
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
