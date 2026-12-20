"""The files of this package.

Every value of a node comes from a YAML file, and every topic and service name from
config/names.yaml. The tuned files are in configs/mobility/nodes/, found through ConfigFiles of
rover_configs. Used by the nodes, the launch files and the tests.
"""

import os

from ament_index_python.packages import get_package_share_directory
from rover_configs import ConfigFiles
from rover_node_kit.launch.names_file import NamesFile

PACKAGE = "rover_drive_control"
# node name -> its tuned parameter file, below configs/
TUNED_FILES = {
    "swerve_kinematics": "mobility/nodes/steering.yaml",
    "wheel_controller": "mobility/nodes/loops.yaml",
    "wheel_odometry": "mobility/nodes/odometry.yaml",
}
# every drive node of this package
NODE_FILES = TUNED_FILES
# the limits of the whole drive stack, below configs/; every node loads it first
LIMITS_FILE = "mobility/limits.yaml"


class PackageFiles:
    """The parameter files of the drive nodes, and the names behind the placeholders.

    The tuned files come from configs/mobility/nodes/ (ConfigFiles); the names from config/ of this
    package.

    Example:
        files = PackageFiles()
        Node(package=PACKAGE, executable="wheel_odometry",
             parameters=files.parameters("wheel_odometry"),
             remappings=files.remappings("wheel_odometry"))
    """

    def __init__(self, share=None, configs=None):
        self._share = share or get_package_share_directory(PACKAGE)
        self._configs = configs or ConfigFiles()

    @staticmethod
    def source(node_name):
        """The file a node's values belong in, as an error message names it."""
        return f"configs/{TUNED_FILES[node_name]}"

    def config(self, name):
        """Path of one file in config/ of this package."""
        return os.path.join(self._share, "config", name)

    def node_file(self, node):
        """Path of the parameter file of a drive node, as a string."""
        return str(self._configs.path(TUNED_FILES[node]))

    def parameters(self, node):
        """The parameter files of a node: the shared rover limits, then the node's own file."""
        return [str(self._configs.path(LIMITS_FILE)), self.node_file(node)]

    def remappings(self, node, renames=()):
        """(placeholder, exact name) pairs of a node. renames: (exact, new) pairs of a machine."""
        return NamesFile.remappings(self.config("names.yaml"), node, renames)

    def cli_args(self, node):
        """ROS arguments that start a node in this process with its files and names."""
        return NamesFile.cli_args(self.parameters(node), self.remappings(node))
