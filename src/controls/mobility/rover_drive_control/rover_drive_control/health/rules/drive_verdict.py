"""One state and a reason in plain words for the whole drive. No ROS.

Each problem found has a state and a level. The first one in this order names the state, and the
reasons of all of them are joined, so the cause upstream shows beside the symptom:

  wheels that send no feedback   commands_lost, no_feedback, wheel_silent
  setpoints that stopped         no_setpoints
  effort that is not sent        no_commands
  the e-stop                     estop
  cmd_vel that stopped           cmd_vel_silent, idle
"""

from dataclasses import dataclass

OK, WARN, ERROR = "ok", "warn", "error"
ALL_GOOD = "all wheels send data and receive commands"


@dataclass(frozen=True)
class StreamFacts:
    """What the streams other than the wheels say.

    Example:
        StreamFacts(setpoints_flow=True, cmd_vel="fresh", cmd_vel_moving=True, estop=False)
    """

    setpoints_flow: bool  # setpoints arrived within their timeout
    cmd_vel: str  # fresh, silent (it came and stopped) or never
    cmd_vel_moving: bool  # the last cmd_vel asked for motion
    estop: bool | None  # None until the e-stop is heard
    commands_expected: bool = True  # False when the wheel loops run elsewhere: no effort arrives


@dataclass(frozen=True)
class Verdict:
    """The state of the drive, its level (ok, warn, error) and why, in words.

    Returned by DriveVerdict.judge; see its example.
    """

    state: str
    level: str
    reason: str


@dataclass(frozen=True)
class _Problem:
    state: str
    level: str
    reason: str


class DriveVerdict:
    """Turns the per wheel reports and the stream facts into one Verdict. Holds no state.

    Example:
        >>> DriveVerdict.judge({}, StreamFacts(True, "fresh", True, False)).state
        'ok'
    """

    @staticmethod
    def judge(wheels, facts):
        """wheels: wheel -> WheelReport, in the wheel order. facts: a StreamFacts."""
        problems = [
            *DriveVerdict._feedback(wheels, facts),
            *DriveVerdict._setpoints(facts),
            *DriveVerdict._commands(wheels, facts),
            *DriveVerdict._estop(facts),
            *DriveVerdict._cmd_vel(facts),
        ]
        faults = [p for p in problems if p.level != OK]
        shown = faults or problems  # a plain idle note never hides behind a fault
        if not shown:
            return Verdict("ok", OK, ALL_GOOD)
        level = ERROR if any(p.level == ERROR for p in shown) else WARN if faults else OK
        return Verdict(shown[0].state, level, "; ".join(p.reason for p in shown))

    @staticmethod
    def _feedback(wheels, facts):
        silent = {w: r.feedback for w, r in wheels.items() if r.feedback.state != "ok"}
        if not silent:
            return []
        if len(silent) == len(wheels):
            sent = all(r.command.state in ("ok", "remote") for r in wheels.values())
            fed = sent and facts.setpoints_flow
            if fed:
                text = (
                    f"commands not reaching {_named(silent)}: setpoints and effort "
                    "flow but no feedback comes back"
                )
                return [_Problem("commands_lost", ERROR, text)]
            return [_Problem("no_feedback", ERROR, "no data coming from any wheel")]
        return [_Problem("wheel_silent", ERROR, f"no data coming from {_named(silent)}")]

    @staticmethod
    def _setpoints(facts):
        if facts.setpoints_flow:
            return []
        return [_Problem("no_setpoints", ERROR, "setpoints silent: no wheel setpoints arrive")]

    @staticmethod
    def _commands(wheels, facts):
        silent = {w: r.command for w, r in wheels.items() if r.command.state != "ok"}
        if not silent or not facts.commands_expected:
            return []
        if len(silent) == len(wheels):
            text = "effort silent: no effort commands arrive for any wheel"
        else:
            pronoun = "it" if len(silent) == 1 else "them"
            text = f"no commands for {_named(silent)}: the effort command leaves {pronoun} out"
        return [_Problem("no_commands", ERROR, text)]

    @staticmethod
    def _estop(facts):
        if facts.estop is not True:
            return []
        return [_Problem("estop", WARN, "e-stop engaged: the wheels are held or cut on purpose")]

    @staticmethod
    def _cmd_vel(facts):
        if facts.estop is True or facts.cmd_vel == "fresh":
            return []  # the e-stop locks cmd_vel, so its silence is no news then
        if facts.cmd_vel == "never":
            text = "cmd_vel never heard: nothing has asked the wheels to move yet"
            return [_Problem("idle", OK, text)]
        if facts.cmd_vel_moving:
            text = "cmd_vel silent: it stopped while asking for motion"
            return [_Problem("cmd_vel_silent", WARN, text)]
        return [_Problem("idle", OK, "cmd_vel silent: nothing asks the wheels to move")]


def _named(links):
    """'wheel fl', 'wheels fl, br' or 'wheel bl (drive)'. links: wheel -> LinkReport, in order."""
    names = [
        f"{wheel} ({', '.join(link.absent)})" if link.state == "missing" else wheel
        for wheel, link in links.items()
    ]
    return f"{'wheel' if len(names) == 1 else 'wheels'} {', '.join(names)}"
