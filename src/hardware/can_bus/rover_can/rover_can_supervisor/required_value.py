"""A value of a parameter file of configs/can, or a stop that names the parameter and the file."""

import sys
from pathlib import Path

import yaml


class RequiredValue:
    """Reads one parameter of a node's block in a parameter file.

    Example:
        >>> RequiredValue.of({"node": {"ros__parameters": {"wait": 4.0}}}, "node", "wait", "x.yaml")
        4.0
    """

    @staticmethod
    def of(blocks, node, name, file):
        """The value of `name` in the block of `node`; exits with a message naming `name` and
        `file` (configs/can/<file>) when it is not there."""
        try:
            return blocks[node]["ros__parameters"][name]
        except (KeyError, TypeError):
            sys.exit(f"parameter {name} is not set; it belongs in configs/can/{file}")

    @staticmethod
    def load(path):
        """The parameter file at `path` as a dict of node blocks."""
        return yaml.safe_load(Path(path).read_text(encoding="utf-8"))
