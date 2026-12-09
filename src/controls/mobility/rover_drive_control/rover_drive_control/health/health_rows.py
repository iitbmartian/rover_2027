"""The drive report as plain rows for a diagnostic array. No ROS."""

import math
from dataclasses import dataclass

from rover_drive_control.health.rules.drive_verdict import ERROR, OK

STATE_WORDS = {"never_seen": "never seen", "stale": "stale", "missing": "missing"}


@dataclass(frozen=True)
class Row:
    """One status: a name, a level (ok, warn, error), a message and text values.

    Example:
        Row("mobility/health/fl", "ok", "ok", {"feedback_state": "ok"})
    """

    name: str
    level: str
    message: str
    values: dict


class HealthRows:
    """Makes the rows of a DriveReport: the drive first, then one for each wheel. Holds no state.

    Example:
        rows = HealthRows.of(health.report(now))
        [row.name for row in rows]  # mobility/health, mobility/health/fl, ...
    """

    TOP = "mobility/health"

    @staticmethod
    def of(report):
        """The rows of `report`. Ages in s have two decimals, or "never"; rates in Hz have one."""
        return [HealthRows._drive(report), *(HealthRows._wheel(w) for w in report.wheels.values())]

    @staticmethod
    def _drive(report):
        values = {
            "state": report.state,
            "estop": "unknown" if report.estop is None else str(report.estop),
            "cmd_vel_age": _age(report.cmd_vel_age),
            "cmd_vel_rate": _rate(report.cmd_vel_rate),
            "setpoint_age": _age(report.setpoint_age),
            "setpoint_rate": _rate(report.setpoint_rate),
            "drive_state": report.drive_state or "unknown",
            "drive_reason": report.drive_reason,
        }
        return Row(HealthRows.TOP, report.level, report.reason, values)

    @staticmethod
    def _wheel(report):
        feedback, command = report.feedback, report.command
        values = {
            "feedback_state": feedback.state,
            "feedback_age": _age(feedback.age),
            "feedback_rate": _rate(feedback.rate),
            "feedback_absent": ", ".join(feedback.absent) if feedback.state == "missing" else "",
            "command_state": command.state,
            "command_age": _age(command.age),
            "command_rate": _rate(command.rate),
            "command_absent": ", ".join(command.absent) if command.state == "missing" else "",
        }
        faults = [
            _words(name, link)
            for name, link in (("feedback", feedback), ("commands", command))
            if link.state not in ("ok", "remote")
        ]
        return Row(
            f"{HealthRows.TOP}/{report.wheel}",
            ERROR if faults else OK,
            "; ".join(faults) or "ok",
            values,
        )


def _words(name, link):
    text = STATE_WORDS[link.state]
    return f"{name} {text} {' '.join(link.absent)}" if link.state == "missing" else f"{name} {text}"


def _age(seconds):
    return "never" if math.isinf(seconds) else f"{seconds:.2f}"


def _rate(hertz):
    return f"{hertz:.1f}"
