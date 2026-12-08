"""Which safety state the drive is in, and why. No ROS."""

from dataclasses import dataclass

# states in which the loops produce effort; the braking ones hold the wheels still
BRAKING_STATES = ("braking", "braking_stale")
ACTIVE_STATES = ("running", *BRAKING_STATES)
REASONS = {
    "init": "not judged yet",
    "running": "",
    "disarmed": "not armed",
    "estop": "e-stop engaged, effort cut",
    "braking": "e-stop engaged, wheels held still",
    "braking_stale": "setpoints stopped arriving, wheels held still",
    "feedback_stale": "a wheel joint has no fresh feedback",
    "setpoints_stale": "no fresh setpoints",
}


@dataclass(frozen=True)
class StateInputs:
    """What the state is judged from.

    Example:
        StateInputs(estop=False, armed=True, alive=True, fresh=True, had_setpoints=True)
    """

    estop: bool
    armed: bool
    alive: bool  # all eight joints have fresh feedback, so one dead wheel stops all of them
    fresh: bool  # the setpoints are fresh
    had_setpoints: bool  # setpoints came at least once


class DriveStateMachine:
    """Holds the current state; judge() names the one the inputs call for.

    Example:
        machine = DriveStateMachine(estop_brake=True, stale_brake=True, remote=False)
        state = machine.judge(StateInputs(False, True, True, True, True))  # "running"
    """

    def __init__(self, estop_brake, stale_brake, remote):
        self.estop_brake = estop_brake  # hold the wheels on e-stop instead of only cutting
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
        if inputs.estop:
            # no braking without feedback or when disarmed, then the effort is cut
            brake = self.estop_brake and inputs.armed and inputs.alive
            return "braking" if brake else "estop"
        if not inputs.armed:
            return "disarmed"
        if not inputs.alive:
            return "feedback_stale"
        if not inputs.fresh:
            # they were there before: whoever sends them has died, so hold the wheels still.
            # Not for remote loops, which have no stopped setpoint to hold.
            held = self.stale_brake and not self.remote and inputs.had_setpoints
            return "braking_stale" if held else "setpoints_stale"
        return "running"
