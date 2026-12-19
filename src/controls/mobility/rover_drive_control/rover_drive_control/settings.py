"""The files of the drive nodes.

Every value of a node and every topic and service name comes from a YAML file of
configs/mobility/nodes/, found through ConfigFiles of rover_configs. Used by the nodes, the launch
files and the tests.
"""

import yaml
from rover_configs import ConfigFiles
from rover_node_kit.launch.names_file import NamesFile

PACKAGE = "rover_drive_control"
# node name -> its parameter file, below configs/
NODE_FILES = {
    "swerve_kinematics": "mobility/nodes/steering.yaml",
    "wheel_controller": "mobility/nodes/loops.yaml",
    "wheel_odometry": "mobility/nodes/odometry.yaml",
    "mobility_health": "mobility/nodes/health.yaml",
    "model_joints": "mobility/nodes/model.yaml",
}
# the limits of the whole drive stack, below configs/; every node loads it first
LIMITS_FILE = "mobility/limits.yaml"
# the exact name behind each placeholder of a node
NAMES_FILE = "mobility/nodes/names.yaml"


class PackageFiles:
    """The parameter files of the drive nodes, and the names behind the placeholders.

    Example:
        files = PackageFiles()
        Node(package=PACKAGE, executable="wheel_odometry",
             parameters=files.parameters("wheel_odometry"),
             remappings=files.remappings("wheel_odometry"))
    """

    def __init__(self, configs=None):
        self._configs = configs or ConfigFiles()

    @staticmethod
    def source(node_name):
        """The file a node's values belong in, as an error message names it."""
        return f"configs/{NODE_FILES.get(node_name, 'mobility/nodes/<feature>.yaml')}"

    def node_file(self, node):
        """Path of the parameter file of a drive node, as a string."""
        return str(self._configs.path(NODE_FILES[node]))

    def owned_value(self, node, name):
        """The value `name` has in the file of `node`, for a node that follows another's value.

        Used where two nodes must always agree, so that one file owns the number.
        """
        with open(self.node_file(node), encoding="utf-8") as file:
            return yaml.safe_load(file)[node]["ros__parameters"][name]

    def parameters(self, node):
        """The parameter files of a node: the shared rover limits, then the node's own file."""
        return [str(self._configs.path(LIMITS_FILE)), self.node_file(node)]

    def remappings(self, node, renames=()):
        """(placeholder, exact name) pairs of a node. renames: (exact, new) pairs of a machine."""
        return NamesFile.remappings(str(self._configs.path(NAMES_FILE)), node, renames)

    def cli_args(self, node):
        """ROS arguments that start a node in this process with its files and names."""
        return NamesFile.cli_args(self.parameters(node), self.remappings(node))
