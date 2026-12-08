"""Write the parameter file of every node into a folder: <node>.yaml. Run by the package build.

Run: python3 -m rover_configs.write_parameters <out folder> [--root <configs folder>]
"""

import argparse
import sys
from pathlib import Path

import yaml

from rover_configs.loader import ConfigError, ConfigLoader
from rover_configs.node_parameters import NodeParameters


class ParameterWriter:
    """Writes NodeParameters as files.

    Example:
        >>> ParameterWriter(ConfigLoader().load()).write("build/ros")  # doctest: +SKIP
    """

    def __init__(self, config):
        self._config = config

    def write(self, folder):
        """Write one file per node; return their paths."""
        folder = Path(folder)
        folder.mkdir(parents=True, exist_ok=True)
        paths = []
        for name, content in NodeParameters(self._config).files().items():
            path = folder / f"{name}.yaml"
            header = "# Written by rover_configs from configs/: edit those files, not this one.\n"
            path.write_text(header + yaml.safe_dump(content, sort_keys=False), encoding="utf-8")
            paths.append(path)
        return paths


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out")
    parser.add_argument("--root", help="the configs folder, default: this source tree")
    args = parser.parse_args()
    root = args.root or Path(__file__).resolve().parents[1]
    try:
        ParameterWriter(ConfigLoader(root).load()).write(args.out)
    except ConfigError as error:
        sys.exit(f"write_parameters: {error}")


if __name__ == "__main__":
    main()
