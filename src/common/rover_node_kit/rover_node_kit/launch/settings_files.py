"""Checks of the parameter files a user hands to a launch file. ROS ignores a block or key that no
node asks for, so a setting kept under an old or misspelt name would be dropped without a word."""

import yaml

# node block of a node that is gone -> the nodes that replace it
GONE_WHEEL_NODES = (
    "can_adapter",
    "wheel_boards",
    "drive_actuator",
    "drive_sensor",
    "wheel",
    "wheel_actuator",
    "wheel_sensor",
    *(f"{w}_{side}" for w in ("fr", "fl", "br", "bl") for side in ("actuator", "sensor")),
)
# the arm boards are commanded by arm_boards or arm_joints, and read by their board nodes
ARM_COMMANDERS = {"wrist": "arm_boards", "base": "arm_boards"}
GONE_ARM_NODES = {
    name: (ARM_COMMANDERS.get(board, "arm_joints"), f"{board}_board")
    for board in ("wrist", "base", "shoulder", "elbow")
    for name in (board, f"{board}_actuator", f"{board}_sensor")
}
RENAMED_NODES = {
    **dict.fromkeys(GONE_WHEEL_NODES, ("wheel_joints", "the adapter of the target")),
    **GONE_ARM_NODES,
    **dict.fromkeys(("odrive", "odrive_actuator", "odrive_sensor"), ("arm_joints",)),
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
    def _read(path):
        with open(path) as f:
            return yaml.safe_load(f) or {}
