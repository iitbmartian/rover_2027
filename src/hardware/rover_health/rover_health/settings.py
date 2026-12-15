"""The files of this package and the QoS its publishers share.

Every value of a health node comes from a YAML file below configs/health/ (found through
ConfigFiles of rover_configs), and every topic name from config/names.yaml of this package. Used by
the nodes, the launch file and the tests.
"""

import os
from dataclasses import dataclass

import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from rover_configs import ConfigFiles

PACKAGE = "rover_health"
# node name -> its parameter files below configs/, in the order they load
NODE_FILES = {
    "power_box_bridge": ("health/power_box.yaml", "health/nodes/power_box_bridge.yaml"),
    "computer_monitor": ("health/computers.yaml", "health/nodes/computer_monitor.yaml"),
    "power_health": ("health/limits.yaml", "health/nodes/power_health.yaml"),
    "computer_health": ("health/limits.yaml", "health/nodes/computer_health.yaml"),
    "health_summary": ("health/limits.yaml", "health/nodes/health_summary.yaml"),
}
RELIABILITY = {
    "best_effort": QoSReliabilityPolicy.BEST_EFFORT,
    "reliable": QoSReliabilityPolicy.RELIABLE,
}


@dataclass(frozen=True)
class SensorQos:
    """The QoS of a sensor stream, from the qos_depth and qos_reliability parameters.

    Example:
        >>> SensorQos(depth=5, reliability="best_effort").profile().depth
        5
    """

    depth: int
    reliability: str  # best_effort or reliable

    def __post_init__(self):
        if self.depth < 1:
            raise ValueError(f"qos_depth must be at least 1, got {self.depth}")
        if self.reliability not in RELIABILITY:
            raise ValueError(
                f"qos_reliability must be best_effort or reliable, got '{self.reliability}'"
            )

    def profile(self):
        """The QoSProfile: volatile, with the depth and reliability given."""
        return QoSProfile(
            depth=self.depth,
            reliability=RELIABILITY[self.reliability],
            durability=QoSDurabilityPolicy.VOLATILE,
        )


class PackageFiles:
    """The parameter files of the health nodes, and the names behind their placeholders.

    Example:
        files = PackageFiles()
        Node(package=PACKAGE, executable="power_box_bridge",
             parameters=files.parameters("power_box_bridge"),
             remappings=files.remappings("power_box_bridge"))
    """

    def __init__(self, share=None, configs=None):
        self._share = share or get_package_share_directory(PACKAGE)
        self._configs = configs or ConfigFiles()

    def parameters(self, node):
        """The parameter files of a node, as strings, in the order they load."""
        return [str(self._configs.path(name)) for name in NODE_FILES[node]]

    def arguments(self, node):
        """The command line arguments that give a node its files and exact topic names.

        Starts with --ros-args, so a test can add -p after them. A launch file passes the same
        files and remappings to the Node action.
        """
        args = ["--ros-args"]
        for path in self.parameters(node):
            args += ["--params-file", path]
        for placeholder, name in self.remappings(node):
            args += ["-r", f"{placeholder}:={name}"]
        return args

    def remappings(self, node, renames=()):
        """(placeholder, exact name) pairs of a node. renames: (exact, new) pairs of a machine."""
        path = os.path.join(self._share, "config", "names.yaml")
        with open(path, encoding="utf-8") as file:
            names = (yaml.safe_load(file) or {}).get(node)
        if not names or not all(names.values()):
            raise RuntimeError(f"names of {node} are unset: set them in {path}")
        renames = dict(renames)
        return [(placeholder, renames.get(name, name)) for placeholder, name in names.items()]
