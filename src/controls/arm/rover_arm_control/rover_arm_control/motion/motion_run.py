"""One motion of the shoulder and the elbow, from the unlock to the end. No ROS."""

import math
from dataclasses import dataclass
from enum import Enum

STILL = (0.0, math.nan)  # (velocity, position): the zero command of arm/joint_cmd
CONTROLS = ("position", "velocity")  # the modes of a joint that moves
WAKE = 1e-6  # rad/s: no motion, but no zero command either, so it starts the axis


@dataclass(frozen=True)
class MotionTimes:
    """The times and the tolerance of a run, under motion: in configs/arm/nodes."""

    unlock: float  # s of zero commands before the joints are asked to start
    engage_timeout: float  # s until every joint has to be in closed loop
    stop: float  # s a cancelled motion takes to come to rest
    settle_timeout: float  # s after the end of the path for the joints to arrive
    goal_tolerance: float  # rad a joint may be from its goal


@dataclass(frozen=True)
class Outcome:
    """How a run ended."""

    success: bool
    message: str


class SpeedPath:
    """A speed for a time, with a ramp at both ends, sampled as a Trajectory is.

    Example:
        >>> SpeedPath(speed=0.2, acceleration=0.4, duration=5.0).sample(0.25)
        ([nan], [0.1])
    """

    def __init__(self, speed, acceleration, duration):
        self._speed, self._acceleration = speed, acceleration
        self.duration = duration

    def sample(self, t):
        """([NaN], [rad/s]) t seconds after the start."""
        most = self._acceleration * max(0.0, min(t, self.duration - t))
        return [math.nan], [math.copysign(min(abs(self._speed), most), self._speed)]


class Phase(Enum):
    """What a run does now."""

    UNLOCK = "unlock"  # zero commands, which end the wait of arm_joints
    ENGAGE = "engage"  # the start of the path, until every joint is in closed loop
    MOVE = "move"
    SETTLE = "settle"  # the end of the path, until the joints are there
    DONE = "done"


class MotionRun:
    """Takes joints along a path, and ends when one of them cannot follow.

    The path does not begin before every joint is in closed loop. stop() slows the motion down along
    its path. The run ends by itself when a joint reports a fault, leaves closed loop or is not
    heard any more. `outcome` is None until the end; a run that failed leaves zero commands to send.

    Args:
        joints: the joints of the path, in its order.
        path: duration in s, and sample(t) with a list of angles and one of speeds. NaN angles ask
            for the speed alone.
        times: the MotionTimes.
        hold: s to stay at the end of the path before the run ends.

    Example:
        run = MotionRun(("elbow",), Trajectory.between((0.0,), (0.5,), limits), times)
        while run.outcome is None:
            commands = run.step({"elbow": status}, now)     # {"elbow": (velocity, position)}
    """

    def __init__(self, joints, path, times, hold=0.0):
        self._joints, self._path, self._times, self._hold = tuple(joints), path, times, hold
        self.phase = Phase.UNLOCK
        self.outcome = None
        self._since = None  # s when the phase began
        self._at = 0.0  # s along the path
        self._rate = 1.0  # of the path's time; falls to 0 while stopping
        self._stopping = False
        self._last = None

    @property
    def remaining(self):
        """s left of the path and the hold."""
        if self.phase is Phase.DONE:
            return 0.0
        if self.phase is Phase.SETTLE:
            return max(0.0, self._hold - (self._last - self._since))
        return self._path.duration - self._at + self._hold

    def stop(self):
        """Come to rest along the path; before the motion began, end at once."""
        self._stopping = True
        if self.phase in (Phase.UNLOCK, Phase.ENGAGE):
            self._end(False, "cancelled")

    def step(self, states, now):
        """{joint: (velocity, position)} for this moment. states: {joint: JointStatus}."""
        if self._since is None:
            self._since = self._last = now
        dt, self._last = max(0.0, now - self._last), now
        problem = "" if self.outcome else self._problem(states, now)
        if problem:
            self._end(False, problem)
        if self.outcome is not None:
            return dict.fromkeys(self._joints, STILL)
        if self.phase is Phase.UNLOCK:
            return self._unlock(states, now)
        if self.phase is Phase.ENGAGE and self._engaged(states):
            self._enter(Phase.MOVE, now)
            dt = 0.0
        if self.phase is Phase.MOVE:
            self._move(dt, now)
        if self.phase is Phase.SETTLE:
            self._settle(states, now)
        return self._commands()

    def _enter(self, phase, now):
        self.phase, self._since = phase, now

    def _end(self, success, message):
        self.phase, self.outcome = Phase.DONE, Outcome(success, message)

    def _problem(self, states, now):
        """Why the run has to end, empty while it can go on."""
        follows = not math.isnan(self._path.sample(0.0)[0][0])
        for joint in self._joints:
            state = states[joint]
            if not state.mode:
                return f"nothing heard of the {joint}"
            if follows and math.isnan(state.angle):
                return f"the {joint} has no angle: {state.reason or 'no new data'}"
            if state.fault and self.phase is not Phase.UNLOCK:
                return f"the {joint} stopped: {state.reason}"
            if self.phase in (Phase.MOVE, Phase.SETTLE) and state.mode not in CONTROLS:
                return f"the {joint} left closed loop: {state.reason or state.mode}"
        waiting = self.phase in (Phase.UNLOCK, Phase.ENGAGE)
        if waiting and now - self._since > self._times.engage_timeout:
            return "the joints did not start: " + ", ".join(
                f"{joint} {states[joint].mode} {states[joint].reason}".strip()
                for joint in self._joints
            )
        return ""

    def _unlock(self, states, now):
        ready = not any(states[joint].fault for joint in self._joints)
        if ready and now - self._since >= self._times.unlock:
            self._enter(Phase.ENGAGE, now)
        return dict.fromkeys(self._joints, STILL)

    def _engaged(self, states):
        wanted = "velocity" if math.isnan(self._path.sample(0.0)[0][0]) else "position"
        return all(states[joint].mode == wanted for joint in self._joints)

    def _move(self, dt, now):
        if self._stopping:  # slow down along the path by slowing down its time
            self._rate = max(0.0, self._rate - dt / self._times.stop)
        self._at = min(self._at + dt * self._rate, self._path.duration)
        if self._rate == 0.0:
            self._end(False, "cancelled")
        elif self._at >= self._path.duration:
            self._enter(Phase.SETTLE, now)

    def _settle(self, states, now):
        """The end of the path: arrived, then held for the rest of the hold."""
        since = now - self._since
        off = {j: abs(states[j].angle - goal) for j, goal in self._goals().items()}
        late = [j for j, error in off.items() if not error <= self._times.goal_tolerance]
        if not late and since >= self._hold:
            self._end(True, "done")
        elif late and since > max(self._hold, self._times.settle_timeout):
            joint = late[0]
            self._end(False, f"the {joint} did not arrive, {off[joint]:.3f} rad from its goal")
        elif self._stopping and since > 0.0:
            self._end(False, "cancelled")

    def _goals(self):
        """{joint: rad} at the end of the path, without the joints that only have a speed."""
        goals = zip(self._joints, self._path.sample(self._path.duration)[0], strict=True)
        return {joint: goal for joint, goal in goals if not math.isnan(goal)}

    def _commands(self):
        angles, speeds = self._path.sample(self._at)
        if self.phase is Phase.ENGAGE:
            speeds = [WAKE if math.isnan(angle) else 0.0 for angle in angles]
        rows = zip(self._joints, angles, speeds, strict=True)
        return {joint: (speed * self._rate, angle) for joint, angle, speed in rows}
