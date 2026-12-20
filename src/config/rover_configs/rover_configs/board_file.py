"""The biobox board file: configs/bio/biobox.yaml, the link to the ESP32-CAM board.

Its block is named after the board, not a node, so it is read as plain YAML. The firmware tests read
the same file. The biobox driver and the biobox controls both use it, so it lives here.
"""

from dataclasses import dataclass, field
from types import MappingProxyType

import yaml

from rover_configs.config_files import ConfigFiles

BOARD_FILE = "bio/biobox.yaml"  # below configs/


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
