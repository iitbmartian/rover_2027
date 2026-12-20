"""The parameters of arm_boards: which change at once, which restart the node, and the checks."""

from rover_node_kit.node.live_changes import LIVE, RESTART, Checks, ParameterTable

PAIR_MOTORS = ("wrist_l", "wrist_r", "base_1", "base_2", "gripper")  # duty motors, -1 to 1
SERVOS = ("gripper_servo",)  # positions, 0 to 1 of the range
BOARD_MOTORS = ("motor1", "motor2")


class ArmParameterTable:
    """The kind and the check of every parameter of arm_boards. Holds no state.

    Live, applied at once: lock.*, timing.* and restart_delay. Restart, rebuilt restart_delay after
    the first change: the motor map and its signs (motors.*) and the servos (servos.*).

    Example:
        table = ArmParameterTable.build()
        table.refusal({"timing.health_timeout": -1.0}, current)  # below zero: refused
    """

    @staticmethod
    def build():
        """The ParameterTable of the node."""
        rows = {"restart_delay": (LIVE, Checks.number("restart_delay", above=0.0))}
        for motor in PAIR_MOTORS:
            prefix = f"motors.{motor}"
            rows[f"{prefix}.board"] = (RESTART, ArmParameterTable._name(f"{prefix}.board"))
            rows[f"{prefix}.motor"] = (RESTART, Checks.one_of(f"{prefix}.motor", BOARD_MOTORS))
            rows[f"{prefix}.sign"] = (RESTART, Checks.sign(f"{prefix}.sign"))
        for servo in SERVOS:
            prefix = f"servos.{servo}"
            rows[f"{prefix}.board"] = (RESTART, ArmParameterTable._name(f"{prefix}.board"))
            rows[f"{prefix}.invert"] = (RESTART, Checks.flag(f"{prefix}.invert"))
        rows["lock.require_zero_after_stop"] = (
            LIVE,
            Checks.flag("lock.require_zero_after_stop"),
        )
        rows["lock.max_command_age"] = (LIVE, Checks.number("lock.max_command_age", at_least=0.0))
        for key in ("status_period", "health_timeout"):
            rows[f"timing.{key}"] = (LIVE, Checks.number(f"timing.{key}", above=0.0))
        return ParameterTable(rows, ArmParameterTable.problem)

    @staticmethod
    def _name(name):
        def check(value):
            if not isinstance(value, str) or not value or not value.replace("_", "").isalnum():
                return f"{name}: {value!r} is not a board name"
            return ""

        return check

    @staticmethod
    def problem(values):
        """Why these values together are wrong, empty when they fit. A value not given is not
        checked."""
        taken = {}
        for motor in PAIR_MOTORS:
            slot = (values.get(f"motors.{motor}.board"), values.get(f"motors.{motor}.motor"))
            if None in slot:
                continue
            if slot in taken:
                return f"motors.{motor} and motors.{taken[slot]} both drive {slot[0]} {slot[1]}"
            taken[slot] = motor
        return ""
