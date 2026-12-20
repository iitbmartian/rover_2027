"""Write the parameter file of every node into a folder: <node>.yaml. Run by the package build.

Run: python3 -m rover_configs.write_parameters <out folder> [--root <configs folder>]
"""

import argparse
import sys
from pathlib import Path

import yaml

from rover_configs.bench_parameters import BenchParameters
from rover_configs.consistency import ConsistencyCheck
from rover_configs.loader import SOURCE_ROOT, ConfigError, ConfigLoader
from rover_configs.node_parameters import NodeParameters
from rover_configs.plain_yaml import PlainYaml


class ParameterWriter:
    """Writes NodeParameters and BenchParameters as files, after the consistency check: an id used
    twice or a safe frame of the wrong length stops the build instead of reaching a node.

    Example:
        >>> ParameterWriter(ConfigLoader().load()).write("build/ros")  # doctest: +SKIP
    """

    def __init__(self, config, root=None):
        self._config = config
        self._root = Path(root) if root else SOURCE_ROOT

    def write(self, folder):
        """Write one file per node; return their paths. ConfigError listing every problem of the
        configuration, and no file written, when it is not consistent."""
        problems = ConsistencyCheck(self._config).problems()
        if problems:
            raise ConfigError("configs/ is not consistent: " + "; ".join(problems))
        folder = Path(folder)
        folder.mkdir(parents=True, exist_ok=True)
        paths = []
        files = NodeParameters(self._config, self._root).files()
        bench = BenchParameters(self._config, self._root).nodes()
        files.update({name: {name: {"ros__parameters": values}} for name, values in bench.items()})
        for name, content in files.items():
            path = folder / f"{name}.yaml"
            header = "# Written by rover_configs from configs/: edit those files, not this one.\n"
            path.write_text(
                header + yaml.dump(content, Dumper=PlainYaml, sort_keys=False), encoding="utf-8"
            )
            paths.append(path)
        return paths


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out")
    parser.add_argument("--root", help="the configs folder, default: configs/ of this checkout")
    args = parser.parse_args()
    root = args.root or SOURCE_ROOT
    try:
        ParameterWriter(ConfigLoader(root).load(), root).write(args.out)
    except ConfigError as error:
        sys.exit(f"write_parameters: {error}")


if __name__ == "__main__":
    main()
