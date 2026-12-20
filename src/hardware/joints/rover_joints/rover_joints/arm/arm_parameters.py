"""The parameters of arm_joints: which change at once, which restart the node, the checks, and the
values as the classes of the arm take them."""

from dataclasses import dataclass

from rover_node_kit.node.live_changes import LIVE, RESTART, Checks, ParameterTable

from rover_joints.arm.arm_joint import JointRules
from rover_joints.arm.joint_zero import JointZero
from rover_joints.arm.odrive.axis_gains import AxisGains
from rover_joints.arm.odrive.odrive_axis import AxisNumbers

JOINTS = ("shoulder", "elbow")
TOPIC_KEYS = ("command", "state", "health")
ENCODERS = ("motor", "joint")  # where the encoder sits that the ODrive controls with
NUMBERS = (
    "closed_loop_state",
    "idle_state",
    "velocity_mode",
    "position_mode",
    "passthrough_input",
    "position_input",
)
STARTS = ("start_step", "start_retry_period", "start_timeout")  # s, under odrive
TIMES = (  # s or Hz, above zero
    "update_rate",
    "health_period",
    "command_timeout",
    "estimate_timeout",
    "health_timeout",
    "restart_gap",
    "following_time",
    "limit_slowdown",
    "restart_delay",
)
GAINS = ("pos_gain", "vel_gain", "vel_integrator_gain")
LIMITS = ("velocity_limit", "current_limit")


class ArmJointsTable:
    """The kind and the check of every parameter of arm_joints. Holds no state.

    Live, applied at once, also while a joint moves: the gains and limits of each ODrive, the joint
    limits, the largest speed, the pose of the zero, and every time.
    Restart, rebuilt restart_delay after the first change: the boards and topics, the joint names,
    gear ratios, encoders and signs, the kept zeros, and the CANSimple numbers.

    Example:
        table = ArmJointsTable.build()
        table.refusal({"joints.elbow.lower": 3.0}, current)   # above upper: refused
    """

    @staticmethod
    def build():
        """The ParameterTable of the node."""
        rows = {n: (LIVE, Checks.number(n, above=0.0)) for n in (*TIMES, "following_error")}
        rows["hold_time"] = (LIVE, Checks.number("hold_time", at_least=0.0))
        for key in TOPIC_KEYS:
            rows[f"topics.{key}"] = (RESTART, Checks.topic(f"topics.{key}", needs="{b}"))
        for key in NUMBERS:
            rows[f"odrive.{key}"] = (RESTART, Checks.whole(f"odrive.{key}", 0, 255))
        for key in STARTS:
            rows[f"odrive.{key}"] = (RESTART, Checks.number(f"odrive.{key}", above=0.0))
        for joint in JOINTS:
            rows.update(ArmJointsTable._joint_rows(f"joints.{joint}"))
        return ParameterTable(rows, ArmJointsTable.problem)

    @staticmethod
    def _joint_rows(joint):
        rows = {
            f"{joint}.joint": (RESTART, ArmJointsTable._name(f"{joint}.joint")),
            f"{joint}.board": (RESTART, ArmJointsTable._name(f"{joint}.board")),
            f"{joint}.gear_ratio": (RESTART, Checks.number(f"{joint}.gear_ratio", above=0.0)),
            f"{joint}.encoder": (RESTART, Checks.one_of(f"{joint}.encoder", ENCODERS)),
            f"{joint}.sign": (RESTART, Checks.sign(f"{joint}.sign")),
            f"{joint}.zero.kept": (RESTART, Checks.flag(f"{joint}.zero.kept")),
            f"{joint}.zero.turns": (RESTART, Checks.number(f"{joint}.zero.turns")),
            f"{joint}.zero.pose": (LIVE, Checks.number(f"{joint}.zero.pose")),
            f"{joint}.lower": (LIVE, Checks.number(f"{joint}.lower")),
            f"{joint}.upper": (LIVE, Checks.number(f"{joint}.upper")),
            f"{joint}.max_velocity": (LIVE, Checks.number(f"{joint}.max_velocity", at_least=0.0)),
        }
        rows.update(
            {f"{joint}.{k}": (LIVE, Checks.number(f"{joint}.{k}", at_least=0.0)) for k in GAINS}
        )
        rows.update(
            {f"{joint}.{k}": (LIVE, Checks.number(f"{joint}.{k}", above=0.0)) for k in LIMITS}
        )
        return rows

    @staticmethod
    def _name(name):
        def check(value):
            if not isinstance(value, str) or not value or not value.replace("_", "").isalnum():
                return f"{name}: {value!r} is not a name"
            return ""

        return check

    @staticmethod
    def problem(values):
        """Why these values together are wrong, empty when they fit. A value not given is not
        checked."""
        boards = {}
        for joint in JOINTS:
            at = f"joints.{joint}"
            lower, upper = values.get(f"{at}.lower"), values.get(f"{at}.upper")
            if lower is not None and upper is not None and not lower < upper:
                return f"{at}.lower {lower} must be below {at}.upper {upper}"
            if values.get(f"{at}.zero.kept") and values.get(f"{at}.encoder") == "motor":
                return f"{at}.zero.kept needs encoder: joint, a motor encoder loses its turns"
            board = values.get(f"{at}.board")
            if board is not None and board in boards:
                return f"{at}.board and joints.{boards[board]}.board are both {board}"
            boards[board] = joint
        return ""


@dataclass(frozen=True)
class ArmSettings:
    """The parameters of arm_joints as its classes take them.

    Args:
        value: value(name) gives a parameter, such as that of a RequiredSettings.

    Example:
        settings = ArmSettings(lambda name: node.get_parameter(name).value)
        settings.gains("elbow").pos_gain
    """

    value: object

    def number(self, name):
        """A parameter as a float."""
        return float(self.value(name))

    def numbers(self):
        """The AxisNumbers of both axes."""
        return AxisNumbers(
            **{k: int(self.value(f"odrive.{k}")) for k in NUMBERS},
            **{k: self.number(f"odrive.{k}") for k in STARTS},
        )

    def gains(self, joint):
        """The AxisGains of a joint's axis."""
        return AxisGains(**{k: self.number(f"joints.{joint}.{k}") for k in (*GAINS, *LIMITS)})

    def rules(self, joint):
        """The JointRules of a joint."""
        own = {k: self.number(f"joints.{joint}.{k}") for k in ("lower", "upper", "max_velocity")}
        shared = (
            "command_timeout",
            "hold_time",
            "following_error",
            "following_time",
            "restart_gap",
            "limit_slowdown",
        )
        return JointRules(**own, **{k: self.number(k) for k in shared})

    def zero(self, joint):
        """The JointZero of a joint, as its encoder and its gear make it."""
        at = f"joints.{joint}"
        on_motor = self.value(f"{at}.encoder") == "motor"
        return JointZero(
            self.number(f"{at}.gear_ratio") if on_motor else 1.0,
            self.number(f"{at}.sign"),
            self.number(f"{at}.zero.turns") if self.value(f"{at}.zero.kept") else None,
        )

    def topic(self, key, joint):
        """The topic of the joint's board: command, state or health."""
        return self.value(f"topics.{key}").replace("{b}", self.value(f"joints.{joint}.board"))
