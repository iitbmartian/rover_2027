"""One joint of the arm: commands in radians to set points of its ODrive axis, with the rules that
hold or stop it. No ROS."""

import math
from dataclasses import dataclass

from rover_node_kit.node.live_changes import ZeroWait

from rover_joints.arm.odrive.odrive_axis import Control, Phase, Setpoint


@dataclass(frozen=True)
class JointRules:
    """The limits and times of one joint, from configs/joints/arm/arm.yaml."""

    lower: float  # rad
    upper: float  # rad
    max_velocity: float  # rad/s either way, 0: none
    command_timeout: float  # s, an older command counts as let go
    hold_time: float  # s the axis holds the joint before its mechanical brake does
    following_error: float  # rad between the target and the joint
    following_time: float  # s the error may last
    restart_gap: float  # s without a reading after which the ODrive counts as restarted
    limit_slowdown: float  # s: near a limit a speed takes the joint no closer than this in time


@dataclass(frozen=True)
class JointCommand:
    """A wish for the joint: a position to follow with its speed, or with a NaN position a speed.

    Example:
        JointCommand(velocity=0.1).zero            # False
        JointCommand(velocity=0.0).zero            # True: stand still
        JointCommand(velocity=0.0, position=0.4)   # go to 0.4 rad
    """

    velocity: float
    position: float = math.nan

    @property
    def zero(self):
        """True for the command to stand still, which unlocks a joint after a stop."""
        return math.isnan(self.position) and self.velocity == 0.0

    @property
    def follows(self):
        """True when it has a position to follow."""
        return not math.isnan(self.position)


@dataclass(frozen=True)
class JointReading:
    """What the joint's encoder said last, in its turns, and when, s."""

    turns: float = math.nan
    turn_rate: float = math.nan
    stamp: float = -math.inf


class ArmJoint:
    """Holds one joint and moves it, through its OdriveAxis and its JointZero.

    A command that is not a zero takes the axis out of rest. Once the commands stop, or are zero,
    the axis holds the joint for hold_time and then goes to rest, where the mechanical brake holds
    it. A brake, a fault and a board that is not ready lock the joint until a zero command arrives.
    A position needs the zero of the joint, stays inside the limits, and has to begin near the
    joint. A speed is slowed toward a limit once the zero is known; without a zero there are no
    limits.

    Example:
        joint = ArmJoint(axis, zero, rules)
        joint.read(JointReading(turns=3.0, turn_rate=0.0, stamp=now))
        joint.command(JointCommand(velocity=0.1), now)
        command = joint.step(usable=True, brake=False, now=now)   # AxisCommand or None
        joint.mode, joint.reason                                  # 'starting', ''
    """

    def __init__(self, axis, zero, rules):
        self.axis = axis
        self.zero = zero
        self.rules = rules
        self.reading = JointReading()
        self.reason = ""  # why the joint does not do what it was told, empty while it does
        self._wait = ZeroWait()
        self._wait.begin()  # a command that is held while the node starts moves nothing
        self._command = None
        self._heard = -math.inf  # when the command came
        self._moved = -math.inf  # when the joint was last told to move
        self._target = None  # the Setpoint last sent in position control, for a hold
        self._off_since = None  # since when the joint has been too far from its target
        self._span = None  # (lowest, highest) rad a position may have during this motion
        self._braked = False

    # -- input --------------------------------------------------------------------
    def read(self, reading):
        """Take what the encoder says. True when the zero was lost: after a gap the ODrive may have
        restarted, and an encoder on the motor then counts from another turn."""
        gap = reading.stamp - self.reading.stamp
        self.reading = reading
        if not self.rules.restart_gap < gap < math.inf:
            return False
        self.axis.gains.lost()
        return self.zero.lost()

    def command(self, command, now):
        """Take a command. One that is no number is refused and changes nothing."""
        numbers = (command.velocity, 0.0 if not command.follows else command.position)
        if not all(math.isfinite(n) for n in numbers):
            self.reason = "the command is not a number"
            return
        if not self._wait.passes(command.zero):
            return
        if command.zero and self.axis.phase is Phase.REST:
            self.reason = ""
        self._command, self._heard = command, now

    def lock(self, reason=""):
        """Drop the command and wait for a zero."""
        self._wait.begin()
        self._command = None
        if reason:
            self.reason = reason

    # -- state --------------------------------------------------------------------
    @property
    def angle(self):
        """rad at the last reading, NaN without a zero."""
        return self.zero.angle(self.reading.turns)

    @property
    def velocity(self):
        """rad/s at the last reading."""
        return self.zero.rate(self.reading.turn_rate)

    @property
    def resting(self):
        """True while the mechanical brake holds the joint."""
        return self.axis.phase is Phase.REST

    @property
    def waiting(self):
        """True while a zero command has to come first."""
        return self._wait.waiting

    @property
    def mode(self):
        """rest, starting, velocity, position, or fault while a stopped joint waits for a zero."""
        if self.resting:
            return "fault" if self._wait.waiting and self.reason else "rest"
        return self.axis.running.value if self.axis.running else "starting"

    def angle_now(self, now):
        """rad, moved on from the last reading with its speed."""
        rate = self.velocity if math.isfinite(self.velocity) else 0.0
        return self.angle + rate * max(0.0, now - self.reading.stamp)

    def set_zero(self, angle):
        """The joint stands at `angle`. Empty when it is set, else why not."""
        if not self.resting:
            return "the joint is not at rest"
        if not math.isfinite(self.reading.turns):
            return "no position of its encoder yet"
        self.zero.set(self.reading.turns, angle)
        return ""

    # -- step ---------------------------------------------------------------------
    def step(self, usable, brake, now):
        """The AxisCommand of this period or None. usable: the board is ready and its numbers are
        fresh."""
        if brake and not self._braked:
            self.lock()
        self._braked = brake
        if not usable:
            if not self.resting:
                self.lock("the axis is not heard any more")
            never_heard = self.reading.stamp == -math.inf
            return None if never_heard else self.axis.step(None, now)
        fault_before = self.axis.fault
        command = self.axis.step(self._setpoint(now), now)
        if self.axis.fault and self.axis.fault != fault_before:
            self.lock(self.axis.fault)
        return command

    def _setpoint(self, now):
        fresh = self._command is not None and now - self._heard <= self.rules.command_timeout
        wish = self._command if fresh and not self._braked else None
        if wish is not None and not wish.zero:
            setpoint = self._follow(wish, now) if wish.follows else self._turn(wish, now)
            if setpoint is not None:
                self._moved = now
                self.reason = ""
            return setpoint
        if self.resting or now - self._moved > self.rules.hold_time:
            self._target = None
            return None
        return self._hold(wish)

    def _hold(self, wish):
        """Stand still: at the last target after a position, at speed 0 otherwise. A zero command
        and the brake end position control."""
        if self._target is not None and wish is None and not self._braked:
            return Setpoint(Control.POSITION, 0.0, self._target.position)
        self._target = None
        return Setpoint(Control.VELOCITY, 0.0)

    def _turn(self, wish, now):
        self._target, self._off_since = None, None
        return Setpoint(Control.VELOCITY, self.zero.turn_rate(self._slowed(wish.velocity, now)))

    def _slowed(self, speed, now):
        """The speed within max_velocity, and small enough near a limit not to run past it."""
        rules = self.rules
        if rules.max_velocity > 0.0:
            speed = max(-rules.max_velocity, min(rules.max_velocity, speed))
        if not self.zero.known:
            return speed
        angle = self.angle_now(now)
        if speed > 0.0:
            return min(speed, max(0.0, rules.upper - angle) / rules.limit_slowdown)
        return max(speed, min(0.0, rules.lower - angle) / rules.limit_slowdown)

    def _follow(self, wish, now):
        """The set point of a position, or None when the joint stops or may not start."""
        if not self.zero.known:
            return self._refuse("a position needs the zero of the joint")
        angle = self.angle_now(now)
        low, high = self._span = self._allowed(angle)
        position = max(low, min(high, wish.position))
        off = abs(position - angle)
        if self.axis.running is not Control.POSITION:
            self._off_since = None
            if off > self.rules.following_error:
                return self._refuse(f"the position is {off:.2f} rad from the joint")
        elif self._too_far(off, now):
            return self._refuse(f"not following, {off:.2f} rad from its target")
        speed = wish.velocity if position == wish.position else 0.0  # a cut target stands still
        if self.rules.max_velocity > 0.0:
            speed = max(-self.rules.max_velocity, min(self.rules.max_velocity, speed))
        self._target = Setpoint(
            Control.POSITION, self.zero.turn_rate(speed), self.zero.turns(position)
        )
        return self._target

    def _allowed(self, angle):
        """The limits, widened to where the joint stood when the motion began: a joint past a limit
        may come back in. The widening only shrinks as the joint moves, so it goes no further
        out."""
        low, high = min(self.rules.lower, angle), max(self.rules.upper, angle)
        if self.axis.running is not Control.POSITION or self._span is None:
            return low, high
        return max(low, min(self._span[0], self.rules.lower)), min(
            high, max(self._span[1], self.rules.upper)
        )

    def _too_far(self, off, now):
        if off <= self.rules.following_error:
            self._off_since = None
            return False
        if self._off_since is None:
            self._off_since = now
        return now - self._off_since > self.rules.following_time

    def _refuse(self, reason):
        self.lock(reason)
        self._target = None
        return None
