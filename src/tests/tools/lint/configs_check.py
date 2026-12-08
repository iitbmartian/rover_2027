#!/usr/bin/env python3
"""Check configs/, the one source of CAN and board configuration.

- Every file loads: no missing value, no key given twice, every node has a class and a board file.
- Node ids are unique on each bus, frames fit 8 bytes, fields fit their frame and their type.
"""

import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO / "configs"))
from rover_configs import ConfigError, ConfigLoader, ConsistencyCheck  # noqa: E402


class ConfigsCheck:
    """Lists the problems of the configs/ folder under `root`.

    Example:
        >>> ConfigsCheck(REPO).problems()  # doctest: +SKIP
        []
    """

    def __init__(self, root):
        self._root = Path(root) / "configs"

    def problems(self):
        """One line per problem; a load error is the only line."""
        try:
            config = ConfigLoader(self._root).load()
        except ConfigError as error:
            return [f"configs/{error}"]
        return ConsistencyCheck(config).problems()


def main():
    errors = ConfigsCheck(REPO).problems()
    for e in errors:
        print("configs_check:", e)
    print(f"configs_check: {len(errors)} problems")
    if errors:
        print("fix: correct the file named, see configs/README.md for the format")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
