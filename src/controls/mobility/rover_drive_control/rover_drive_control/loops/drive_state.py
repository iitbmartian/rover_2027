"""Which safety state the drive is in, and why. No ROS."""

from dataclasses import dataclass

WAITING_REASON = "joint_states are back, waiting for the command to be at rest"
# states in which the loops produce effort; the braking ones hold the wheels still
BRAKING_STATES = ("braking", "braking_stale")
ACTIVE_STATES = ("running", *BRAKING_STATES)
REASONS = {
    "init": "not judged yet",
    "running": "",
    "brake_cut": "brake engaged, effort cut",
    "braking": "brake engaged, wheels held still",
    "braking_stale": "setpoints stopped arriving, wheels held still",
    "feedback_stale": "no_joint_states",
    "setpoints_stale": "no fresh setpoints",
}


@dataclass(frozen=True)
class StateInputs:
    """What the state is judged from.

    Example:
        StateInputs(brake=False, feedback=True, waiting=False, fresh=True, had_setpoints=True)
    """

    brake: bool
    feedback: bool  # joint_states came within the feedback timeout
    waiting: bool  # they were lost and the command has not been at rest since
    fresh: bool  # the setpoints are fresh
    had_setpoints: bool  # setpoints came at least once


class DriveStateMachine:
    """Holds the current state; judge() names the one the inputs call for.

    Example:
        machine = DriveStateMachine(brake_hold=True, stale_brake=True, remote=False)
        state = machine.judge(StateInputs(False, True, False, True, True))  # "running"
    """

    def __init__(self, brake_hold, stale_brake, remote):
        self.brake_hold = brake_hold  # hold the wheels on brake instead of only cutting
        self.stale_brake = stale_brake
        self.remote = remote
        self._state = "init"
        self.waiting = False  # joint_states are back, the command is not at rest yet

    @property
    def state(self):
        """The state last entered."""
        return self._state

    @property
    def reason(self):
        """Why the drive is not running, empty while running."""
        if self._state == "feedback_stale" and self.waiting:
            return WAITING_REASON
        return REASONS[self._state]

    def enter(self, state):
        """Make `state` the current one."""
        self._state = state

    def judge(self, inputs):
        """The state these inputs call for."""
        if inputs.brake:
            # no braking without joint_states, then the effort is cut
            brake = self.brake_hold and inputs.feedback
            return "braking" if brake else "brake_cut"
        if not inputs.feedback or inputs.waiting:
            return "feedback_stale"
        if not inputs.fresh:
            # they were there before: whoever sends them has died, so hold the wheels still.
            # Not for remote loops, which have no stopped setpoint to hold.
            held = self.stale_brake and not self.remote and inputs.had_setpoints
            return "braking_stale" if held else "setpoints_stale"
        return "running"
