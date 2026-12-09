"""Build sensor_msgs/Joy contents from the joystick mapping of rover_teleop, and know the steering
modes from the steering settings (configs/mobility/nodes/steering.yaml) that the mode button
steps through."""

from dataclasses import dataclass
from pathlib import Path

import yaml


@dataclass(frozen=True)
class Frame:
    axes: tuple
    buttons: tuple


@dataclass(frozen=True)
class JoyPad:
    """The pad as teleop_joy reads it. An index of -1 is a control the pad has not got. Without
    a dead man (require_deadman false, or no button) the stick alone drives, and a "deadman" held
    in `frame` is left out.

    Example:
        JoyPad.load("devices/xbox.yaml", "nodes/steering.yaml").frame(0.5, held=("deadman",))
    """

    axes: dict  # control -> index
    inverted: dict
    buttons: dict
    modes: tuple
    deadman: bool = True

    @classmethod
    def load(cls, device, steering):
        pad = cls._parameters(device)

        def indexes(prefix):
            return {k[len(prefix) :]: v for k, v in pad.items() if k.startswith(prefix)}

        data = yaml.safe_load(Path(steering).read_text(encoding="utf-8"))
        modes = tuple(data["swerve_kinematics"]["ros__parameters"]["modes"])
        buttons = indexes("button_")
        deadman = pad.get("require_deadman", True) and buttons.get("deadman", -1) >= 0
        return cls(indexes("axis_"), indexes("invert_"), buttons, modes, deadman)

    @staticmethod
    def _parameters(path):
        data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
        return data["teleop_joy"]["ros__parameters"]

    def has(self, button):
        return self.buttons.get(button, -1) >= 0

    def frame(self, stick=0.0, held=()):
        """Forward stick at `stick` of full, with the named buttons down."""
        axes = [0.0] * (max(self.axes.values()) + 1)
        buttons = [0] * (max(self.buttons.values()) + 1)
        axes[self.axes["vx"]] = -stick if self.inverted.get("vx") else stick
        for name in held:
            if name == "deadman" and not self.deadman:
                continue
            if not self.has(name):
                raise ValueError(f"the pad mapping has no button_{name}")
            buttons[self.buttons[name]] = 1
        return Frame(tuple(axes), tuple(buttons))

    def next_mode(self, mode):
        return self.modes[(self.modes.index(mode) + 1) % len(self.modes)]
