"""The files of this package, and the board file of the biobox.

Every value of a node comes from its file in config/<feature>/ of this package, and every topic,
service and action name from config/names.yaml. The board's link (ports, packet layouts, the
Peltier timeout and the box addresses) is configs/bio/biobox.yaml, shared with the firmware tests,
and is read as plain YAML because its block is named after the board, not a node. Used by the
nodes, the launch file and the tests.
"""

import os
from dataclasses import dataclass, field
from types import MappingProxyType

import yaml
from ament_index_python.packages import get_package_share_directory
from rover_configs import ConfigFiles
from rover_node_kit.launch.names_file import NamesFile

PACKAGE = "rover_biobox"
BOARD_FILE = "bio/biobox.yaml"  # below configs/
# node name -> its parameter file below config/, one folder per feature
NODE_FILES = {
    "biobox_driver": "boxes/biobox_driver.yaml",
    "box_supervisor": "boxes/box_supervisor.yaml",
    "assay_supervisor": "assay/assay_supervisor.yaml",
    "assay_model": "assay/assay_model.yaml",
    "panorama_supervisor": "panorama/panorama_supervisor.yaml",
    "panorama_stitcher": "panorama/panorama_stitcher.yaml",
}
NODES = tuple(NODE_FILES)


class PackageFiles:
    """The parameter file of each node, and the names behind its placeholders.

    Example:
        files = PackageFiles()
        node = AssayModelNode(cli_args=files.cli_args("assay_model"))
    """

    def __init__(self, share=None):
        self._share = share or get_package_share_directory(PACKAGE)

    def parameters(self, node):
        """The parameter files of a node, as strings, in the order they load."""
        if node not in NODES:
            raise KeyError(f"{node} is not a node of {PACKAGE}")
        return [os.path.join(self._share, "config", NODE_FILES[node])]

    def remappings(self, node, renames=()):
        """(placeholder, exact name) pairs of a node. renames: (exact, new) pairs of a machine."""
        return NamesFile.remappings(self.names_path(), node, renames)

    def names_path(self):
        """config/names.yaml in the installed share."""
        return os.path.join(self._share, "config", "names.yaml")

    def cli_args(self, node):
        """ROS arguments that start a node in this process with its files and names."""
        return NamesFile.cli_args(self.parameters(node), self.remappings(node))

    @staticmethod
    def source(node):
        """Where a missing value of a node is set, for the error that names it."""
        return f"config/{NODE_FILES[node]} of {PACKAGE}"


@dataclass(frozen=True)
class BoardFile:
    """The values of configs/bio/biobox.yaml: `values` is its biobox.ros__parameters mapping.

    Example:
        values = BoardFile.load().values
        values["feed_port"]  # 5000
    """

    path: str
    values: MappingProxyType = field(repr=False)

    @classmethod
    def load(cls, path=None):
        """The board file at path, or configs/bio/biobox.yaml found by ConfigFiles."""
        path = str(path or ConfigFiles().path(BOARD_FILE))
        with open(path, encoding="utf-8") as file:
            data = yaml.safe_load(file) or {}
        try:
            values = data["biobox"]["ros__parameters"]
        except (KeyError, TypeError) as error:
            raise ValueError(f"{path}: no biobox.ros__parameters block") from error
        return cls(path, MappingProxyType(values))

    def require(self, key):
        """The value of key, or a ValueError that names the key and the file."""
        if key not in self.values:
            raise ValueError(f"{self.path}: {key} is missing")
        return self.values[key]
