"""The files of this package.

Every value of a node comes from a YAML file, and every topic and service name from
config/names.yaml. The tuned files are in configs/mobility/nodes/, found through ConfigFiles of
rover_configs; model_joints is wiring and keeps config/model.yaml in this package. Used by the
nodes, the launch files and the tests.
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from rover_configs import ConfigFiles

PACKAGE = "rover_drive_control"
# node name -> its tuned parameter file, below configs/
TUNED_FILES = {
    "swerve_kinematics": "mobility/nodes/steering.yaml",
    "wheel_controller": "mobility/nodes/loops.yaml",
    "wheel_odometry": "mobility/nodes/odometry.yaml",
    "mobility_health": "mobility/nodes/health.yaml",
    "autotune": "mobility/nodes/autotune.yaml",
}
# node name -> more tuned files, loaded after its own file in this order, below configs/
EXTRA_FILES = {"wheel_controller": ("mobility/nodes/dynamic.yaml",)}
# the limits of the whole drive stack, below configs/; every node loads it first
LIMITS_FILE = "mobility/limits.yaml"
# the e-stop timeout of the nodes that stop the wheels when the e-stop goes silent, below configs/
ESTOP_FILE = "mobility/estop_timeout.yaml"
# the nodes that read estop_timeout, so they load ESTOP_FILE after the limits
ESTOP_FOLLOWERS = ("swerve_kinematics", "wheel_controller")
# node name -> its wiring file, in config/ of this package
WIRING_FILES = {"model_joints": "model.yaml"}
# every drive node of this package, in the order its file is named above
NODE_FILES = {**TUNED_FILES, **WIRING_FILES}


class PackageFiles:
    """The parameter files of the drive nodes, and the names behind the placeholders.

    The tuned files come from configs/mobility/nodes/ (ConfigFiles); the names and the wiring file
    of model_joints from config/ of this package.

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
        if node_name in TUNED_FILES:
            return f"configs/{TUNED_FILES[node_name]}"
        return f"config/{WIRING_FILES.get(node_name, '<feature>.yaml')} of {PACKAGE}"

    def config(self, name):
        """Path of one file in config/ of this package."""
        return os.path.join(self._share, "config", name)

    def node_file(self, node):
        """Path of the parameter file of a drive node, as a string."""
        if node in TUNED_FILES:
            return str(self._configs.path(TUNED_FILES[node]))
        return self.config(WIRING_FILES[node])

    def owned_value(self, node, name):
        """The value `name` has in the file of `node`, for a node that follows another's value.

        Used where two nodes must always agree, so that one file owns the number.
        """
        with open(self.node_file(node), encoding="utf-8") as file:
            return yaml.safe_load(file)[node]["ros__parameters"][name]

    def parameters(self, node):
        """The parameter files of a node: the shared rover limits first, the e-stop timeout for a
        node that follows the e-stop with one, then the node's own file and its extra files."""
        shared = [LIMITS_FILE, *([ESTOP_FILE] if node in ESTOP_FOLLOWERS else [])]
        extra = [str(self._configs.path(name)) for name in EXTRA_FILES.get(node, ())]
        return [*(str(self._configs.path(name)) for name in shared), self.node_file(node), *extra]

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
