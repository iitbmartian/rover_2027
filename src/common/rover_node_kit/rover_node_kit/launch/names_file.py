"""The placeholder names of a package's nodes, and the ROS arguments that start one in a process."""

import yaml


class NamesFile:
    """Reads `config/names.yaml` of a package and builds the arguments of a node. Holds no state.

    The file maps a node to `{placeholder in the code: exact name}`. A missing or empty entry stops
    the start with the file's path.

    Example:
        NamesFile.remappings("/share/rover_x/config/names.yaml", "x_node")
        # [("cmd", "cmd_vel")]
        NamesFile.cli_args(["/a/limits.yaml"], [("cmd", "cmd_vel")])
        # ["--ros-args", "--params-file", "/a/limits.yaml", "-r", "cmd:=cmd_vel"]
    """

    @staticmethod
    def remappings(path, node, renames=()):
        """(placeholder, exact name) pairs of a node. renames: (exact, new) pairs of a machine."""
        with open(path, encoding="utf-8") as file:
            names = (yaml.safe_load(file) or {}).get(node)
        if not names or not all(names.values()):
            raise RuntimeError(f"names of {node} are unset: set them in {path}")
        renames = dict(renames)
        return [(placeholder, renames.get(name, name)) for placeholder, name in names.items()]

    @staticmethod
    def cli_args(parameter_files, remappings):
        """ROS arguments that start a node in this process with its files and names."""
        args = ["--ros-args"]
        for path in parameter_files:
            args += ["--params-file", path]
        for placeholder, name in remappings:
            args += ["-r", f"{placeholder}:={name}"]
        return args
