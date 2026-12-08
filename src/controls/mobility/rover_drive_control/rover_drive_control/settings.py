"""Required node parameters and the files of this package.

Every value of a node comes from a YAML file, and every topic and service name from
config/names.yaml. Used by the nodes, the launch files and the tests.
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from rcl_interfaces.msg import ParameterDescriptor

PACKAGE = "rover_drive_control"
# node name -> its parameter file in config/
NODE_FILES = {
    "swerve_kinematics": "steering.yaml",
    "wheel_controller": "loops.yaml",
    "wheel_odometry": "odometry.yaml",
    "model_joints": "model.yaml",
}


class RequiredSettings:
    """Reads parameters that have no value in code. A missing one stops the node by name.

    Example:
        settings = RequiredSettings(node)
        rate = float(settings.read("update_rate"))
    """

    def __init__(self, node):
        self._node = node

    def read(self, name):
        """The value of `name`, or a ValueError that names it and the file it belongs in."""
        if not self._node.has_parameter(name):
            descriptor = ParameterDescriptor(dynamic_typing=True)
            self._node.declare_parameter(name, None, descriptor)
        value = self._node.get_parameter(name).value
        if value is None:
            file = NODE_FILES.get(self._node.get_name(), "<feature>.yaml")
            raise ValueError(f"parameter {name} is not set: pass config/{file} of {PACKAGE}")
        return value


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
