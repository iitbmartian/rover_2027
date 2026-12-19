"""The signs of each wheel motor and the scale of its reading, as the real rover's wheel_boards
block gives them."""

import yaml
from rover_configs import ConfigFiles

TARGET_FILE = "mobility/targets/real_drive.yaml"


class CommandSigns:
    """cmd_sign, read_sign and read_scale of every joint in the wheel_boards block of the real
    rover's target file.

    The board nodes pass a duty to the frame as it is, and a reading from it, so a window
    that talks to a board directly applies them itself.

    Example:
        signs = CommandSigns.load()
        signs.of("bl_steer")              # -1.0
        signs.reading("fr_drive", -1.0)   # 1.9: the true speed for what the board reports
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

    def reading(self, joint, value):
        """A board's angle or speed as the joint's own, as wheel_boards gives it to the loops."""
        own = self._joints.get(joint) or {}
        return float(own.get("read_sign", 1.0)) * float(own.get("read_scale", 1.0)) * value
