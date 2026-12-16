"""The sign of each wheel motor's duty, as the real rover's wheel_boards block gives it."""

import yaml
from rover_configs import ConfigFiles

TARGET_FILE = "mobility/targets/real_drive.yaml"


class CommandSigns:
    """cmd_sign of every joint in the wheel_boards block of the real rover's target file.

    The board nodes pass a duty to the frame as it is, so a window that commands a board directly
    applies the sign itself.

    Example:
        signs = CommandSigns.load()
        signs.of("fr_steer")  # -1.0
    """

    def __init__(self, joints):
        self._joints = joints

    @classmethod
    def load(cls, path=None):
        """The signs of the file at `path`, default: the real rover's target file."""
        path = path or ConfigFiles().path(TARGET_FILE)
        with open(path, encoding="utf-8") as stream:
            block = yaml.safe_load(stream)["wheel_boards"]["ros__parameters"]
        return cls(block.get("joints", {}))

    def of(self, joint):
        """1.0 or -1.0; 1.0 for a joint the block does not name."""
        return float((self._joints.get(joint) or {}).get("cmd_sign", 1.0))
