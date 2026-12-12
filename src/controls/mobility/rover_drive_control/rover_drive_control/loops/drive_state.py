"""Which safety state the drive is in, and why. No ROS."""

from dataclasses import dataclass

# states in which the loops produce effort; the braking ones hold the wheels still
BRAKING_STATES = ("braking", "braking_stale")
ACTIVE_STATES = ("running", *BRAKING_STATES)
REASONS = {
    "init": "not judged yet",
    "running": "",
    "brake_cut": "brake engaged, effort cut",
    "braking": "brake engaged, wheels held still",
    "braking_stale": "setpoints stopped arriving, wheels held still",
    "feedback_stale": "no wheel has fresh feedback, effort cut",
    "setpoints_stale": "no fresh setpoints",
}


@dataclass(frozen=True)
class StateInputs:
    """What the state is judged from.

    Example:
        StateInputs(brake=False, any_fresh=True, fresh=True, had_setpoints=True)
    """

    brake: bool
    any_fresh: bool  # at least one joint has fresh feedback; wheels with old feedback stop alone
    fresh: bool  # the setpoints are fresh
    had_setpoints: bool  # setpoints came at least once


class DriveStateMachine:
    """Holds the current state; judge() names the one the inputs call for.

    Example:
        machine = DriveStateMachine(brake_hold=True, stale_brake=True, remote=False)
        state = machine.judge(StateInputs(False, True, True, True))  # "running"
    """

    def __init__(self, brake_hold, stale_brake, remote):
        self.brake_hold = brake_hold  # hold the wheels on brake instead of only cutting
        self.stale_brake = stale_brake
        self.remote = remote
        self._state = "init"

    @property
    def state(self):
        """The state last entered."""
        return self._state

    @property
    def reason(self):
        """Why the drive is not running, empty while running."""
        return REASONS[self._state]

    def enter(self, state):
        """Make `state` the current one."""
        self._state = state

    def judge(self, inputs):
        """The state these inputs call for."""
        if inputs.brake:
            # no braking without any feedback, then the effort is cut. A wheel with old feedback
            # gets no effort, the others brake.
            brake = self.brake_hold and inputs.any_fresh
            return "braking" if brake else "brake_cut"
        if not inputs.any_fresh:
            return "feedback_stale"
        if not inputs.fresh:
            # they were there before: whoever sends them has died, so hold the wheels still.
            # Not for remote loops, which have no stopped setpoint to hold.
            held = self.stale_brake and not self.remote and inputs.had_setpoints
            return "braking_stale" if held else "setpoints_stale"
        return "running"
