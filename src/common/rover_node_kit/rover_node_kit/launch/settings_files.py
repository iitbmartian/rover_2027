"""Checks of the parameter files a user hands to a launch file. ROS ignores a block or key that no
node asks for, so a setting kept under an old or misspelt name would be dropped without a word."""

import yaml

# node block of a node that is gone -> the nodes that replace it
GONE_WHEEL_NODES = (
    "can_adapter",
    "drive_actuator",
    "drive_sensor",
    "wheel",
    "wheel_actuator",
    "wheel_sensor",
    *(f"{w}_{side}" for w in ("fr", "fl", "br", "bl") for side in ("actuator", "sensor")),
)
# the wrist and the link base are commanded by arm_boards, and read by their board nodes
GONE_ARM_NODES = {
    name: ("arm_boards", f"{board}_board")
    for board in ("wrist", "base")
    for name in (board, f"{board}_actuator", f"{board}_sensor")
}
RENAMED_NODES = {
    **dict.fromkeys(GONE_WHEEL_NODES, ("wheel_boards",)),
    **GONE_ARM_NODES,
    "odrive": ("odrive_actuator", "odrive_sensor"),
}


class SettingsFiles:
    """Refuses a parameter file whose settings would be dropped. Holds no state.

    Example:
        SettingsFiles.refuse_renamed_nodes([extra_params])
    """

    @staticmethod
    def refuse_renamed_nodes(paths):
        """RuntimeError if a file has a block of a node that is gone. Empty paths are skipped."""
        found = []
        for path in filter(None, paths):
            for block in SettingsFiles._read(path):
                node = str(block).lstrip("/")
                if node in RENAMED_NODES:
                    new = " or ".join(RENAMED_NODES[node])
                    found.append(f"{path}: node {node} is gone, put each setting under {new}")
        if found:
            raise RuntimeError("; ".join(found))

    @staticmethod
    def refuse_unknown_settings(path, known):
        """RuntimeError if the file at path sets something that the file at known does not list:
        for directions.yaml, whose shipped file names every setting."""
        shipped = SettingsFiles._read(known)
        found = []
        for block, content in SettingsFiles._read(path).items():
            node = str(block).lstrip("/")
            if node not in shipped:
                found.append(f"node {node}")
                continue
            unknown = SettingsFiles._names(content or {}) - SettingsFiles._names(shipped[node])
            found += [f"{node}: {n.removeprefix('ros__parameters.')}" for n in sorted(unknown)]
        if found:
            raise RuntimeError(f"{path}: not a setting of {known}: {', '.join(found)}")

    @staticmethod
    def _read(path):
        with open(path) as f:
            return yaml.safe_load(f) or {}

    @staticmethod
    def _names(tree, prefix=""):
        """The dotted names of the values in a nested mapping."""
        if not isinstance(tree, dict):
            return {prefix}
        return {
            n
            for k, v in tree.items()
            for n in SettingsFiles._names(v, f"{prefix}.{k}" if prefix else str(k))
        }
