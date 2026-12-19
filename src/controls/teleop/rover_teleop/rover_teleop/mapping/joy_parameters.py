"""The parameters of teleop_joy: which change while it runs, and the checks."""

from rover_node_kit.node.live_changes import LIVE, Checks, ParameterTable

from rover_teleop.arm.arm_context import ArmContext
from rover_teleop.mapping.drive_context import DriveContext
from rover_teleop.mapping.operator_settings import NAMES

DRIVE_AXES = ("vx", "vy", "wz")
AXES = (*DRIVE_AXES, "scale")
ARM = ArmContext.AXES
BUTTONS = ("deadman", "brake", "mode", "context", "scale_up", "scale_down", "arm_mode")
NUMBERS = (
    "accel",
    "decel",
    "stop_decel",
    "yaw_accel",
    "yaw_brake_factor",
    "deadband",
    "expo",
    "joy_timeout",
)
FLAGS = ("require_deadman", "drive_and_arm", "square_stick")
KINDS = (  # parameter prefix, controls
    ("axis", (*AXES, *ARM)),
    ("invert", (*AXES, *ARM)),
    ("button", BUTTONS),
    ("buttons", ARM),
    ("triggers", ARM),
)
AT_START = ("update_rate", "speed_scale", "idle_zeros", "joy_topic", *NAMES)


class JoyParameterTable:
    """The kind and the check of every parameter of teleop_joy, for tools that show them. The node
    itself checks a change as a whole (JoyMapperNode).

    Live: the ramps, the stick shaping, the axes and buttons, the dead man and the top speeds. At
    start only: the names and the rates.

    Example:
        >>> JoyParameterTable.build().refusal({"deadband": 1.0}, {})
        'deadband: 1.0 is not below 1.0'
    """

    @staticmethod
    def build():
        """The ParameterTable of the node."""
        rows = {n: (LIVE, Checks.number(n, at_least=0.0)) for n in NUMBERS}
        rows["deadband"] = (LIVE, Checks.number("deadband", at_least=0.0, below=1.0))
        rows["expo"] = (LIVE, Checks.number("expo", at_least=0.0, at_most=1.0))
        rows["joy_timeout"] = (LIVE, Checks.number("joy_timeout", above=0.0))
        for name in ("speed_scale_step", "release_zeros"):
            rows[name] = (LIVE, Checks.number(name, above=0.0))
        for context in (DriveContext.make(), ArmContext.make()):
            rows.update({n: (LIVE, Checks.number(n, at_least=0.0)) for n in context.limits})
        for kind, keys in KINDS:
            for name in (f"{kind}_{key}" for key in keys):
                rows[name] = (LIVE, JoyParameterTable._control(kind, name))
        rows.update({n: (LIVE, Checks.flag(n)) for n in FLAGS})
        rows.update({n: Checks.at_start(n) for n in AT_START})
        return ParameterTable(rows)

    @staticmethod
    def _control(kind, name):
        if kind == "invert":
            return Checks.flag(name)
        index = Checks.whole(name, -1, 63)  # -1 disables the control
        if kind in ("axis", "button"):
            return index

        def pair(value):
            if not isinstance(value, list | tuple) or len(value) != 2:
                return f"{name}: {value!r} is not a pair: plus, minus"
            return index(value[0]) or index(value[1])

        return pair
