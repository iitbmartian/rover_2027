"""Is data coming from every wheel and are commands going to every wheel. No ROS.

The node tells this class what arrived and when, and asks for a report. Times are seconds on the
node's clock.
"""

from dataclasses import dataclass, replace

from rover_drive_control.health.rules.arrival_log import ArrivalLog
from rover_drive_control.health.rules.drive_verdict import DriveVerdict, StreamFacts
from rover_drive_control.health.rules.wheel_links import WHEEL_JOINTS, LinkReport, WheelLinks

REMOTE_LINK = LinkReport("remote", 0.0, 0.0, ())  # the loops run elsewhere, no effort comes here

CMD_VEL, SETPOINTS = "cmd_vel", "wheel_setpoints"  # keys of the streams that have no wheel


@dataclass(frozen=True)
class WheelReport:
    """The data from one wheel and the commands to it.

    Made by DriveHealth.report; see its example.
    """

    wheel: str
    feedback: LinkReport  # the wheel's data coming in
    command: LinkReport  # the effort command going out, state "remote" when none is expected


@dataclass(frozen=True)
class DriveReport:
    """The whole drive at one moment: state, level, reason, each wheel, the other streams.

    Made by DriveHealth.report; see its example.
    """

    state: str  # ok, idle, brake, cmd_vel_silent, commands_lost, no_feedback, wheel_silent, ...
    level: str  # ok, warn or error
    reason: str  # in plain words
    wheels: dict  # wheel -> WheelReport, in the wheel order
    cmd_vel_age: float  # s, infinite until the first one
    cmd_vel_rate: float  # Hz
    setpoint_age: float  # s
    setpoint_rate: float  # Hz
    brake: bool | None  # None until the brake is heard
    drive_state: str | None  # what wheel_controller says, None until it has said it
    drive_reason: str


class DriveHealth:
    """Collects arrivals and judges them.

    Example:
        health = DriveHealth(HealthLimits(0.3, 0.3, 0.3, 0.5, 2.0))
        health.take_feedback(JOINTS, now=1.0)    # the joints a feedback message carried
        health.take_commands(JOINTS, now=1.0)    # the joints an effort message named
        health.take_setpoints(now=1.0)
        health.take_cmd_vel(moving=True, now=1.0)
        health.report(now=1.1).state             # "ok"

    With remote=True the wheel loops run on another machine and this one never sees an effort
    command, so the command links are not judged and no_commands is never raised.
    """

    def __init__(self, limits, remote=False):
        self._limits = limits
        self._remote = remote
        window = limits.rate_window
        self._feedback, self._commands, self._streams = (ArrivalLog(window) for _ in range(3))
        self._feedback_links = WheelLinks(self._feedback, limits.feedback_timeout)
        self._command_links = WheelLinks(self._commands, limits.command_timeout)
        self._moving = False
        self._brake = None
        self._drive_state, self._drive_reason = None, ""

    @property
    def limits(self):
        """The HealthLimits this judges by."""
        return self._limits

    def set_limits(self, limits):
        """New ages, kept apart from what was heard so far. The rate window stays."""
        self._limits = replace(limits, rate_window=self._limits.rate_window)
        self._feedback_links.set_timeout(limits.feedback_timeout)
        self._command_links.set_timeout(limits.command_timeout)

    def take_feedback(self, joints, now):
        """The joints that a feedback message carried usable data for."""
        for joint in joints:
            self._feedback.note(joint, now)

    def take_commands(self, joints, now):
        """The joints that an effort command named."""
        for joint in joints:
            self._commands.note(joint, now)

    def take_setpoints(self, now):
        """A wheel setpoints message arrived."""
        self._streams.note(SETPOINTS, now)

    def take_cmd_vel(self, moving, now):
        """A cmd_vel arrived. moving: it asks for motion."""
        self._moving = moving
        self._streams.note(CMD_VEL, now)

    def set_brake(self, engaged):
        """The brake as last heard."""
        self._brake = bool(engaged)

    def set_drive_state(self, state, reason):
        """What wheel_controller says about the drive, passed through to the report."""
        self._drive_state, self._drive_reason = state, reason

    def report(self, now):
        """The DriveReport at time `now`."""
        wheels = {
            wheel: WheelReport(
                wheel,
                self._feedback_links.report(wheel, now),
                REMOTE_LINK if self._remote else self._command_links.report(wheel, now),
            )
            for wheel in WHEEL_JOINTS
        }
        limits, log = self._limits, self._streams
        cmd_vel_age, setpoint_age = log.age(CMD_VEL, now), log.age(SETPOINTS, now)
        facts = StreamFacts(
            setpoints_flow=setpoint_age <= limits.setpoint_timeout,
            cmd_vel=self._cmd_vel_state(cmd_vel_age),
            cmd_vel_moving=self._moving,
            brake=self._brake,
            commands_expected=not self._remote,
        )
        verdict = DriveVerdict.judge(wheels, facts)
        return DriveReport(
            state=verdict.state,
            level=verdict.level,
            reason=verdict.reason,
            wheels=wheels,
            cmd_vel_age=cmd_vel_age,
            cmd_vel_rate=log.rate(CMD_VEL, now),
            setpoint_age=setpoint_age,
            setpoint_rate=log.rate(SETPOINTS, now),
            brake=self._brake,
            drive_state=self._drive_state,
            drive_reason=self._drive_reason,
        )

    def _cmd_vel_state(self, age):
        if age <= self._limits.cmd_vel_timeout:
            return "fresh"
        return "silent" if self._streams.seen(CMD_VEL) else "never"
