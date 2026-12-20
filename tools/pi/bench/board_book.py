"""The newest reading of each board, and its text. No ROS."""

import math
from collections import deque
from dataclasses import dataclass

HEARTBEAT_LOST = "not heard"
RATE_WINDOW = 1.0  # s of states counted for the rate
WORDS = {"axis_state": {1: "idle", 8: "closed loop"}}  # ODrive CANSimple axis states
NONE = -1  # an integer of a message that was not heard
WIDTH = 13  # characters of the names
# of a motor: (the field in hw/<board>/state, what the page calls it, unit)
MOTOR = (
    ("current", "current", "A"),
    ("encoder.count", "encoder", "count"),
    ("magnetic_encoder.count", "magnet", "count"),
    ("imu.gyro_rate", "gyro", "rad/s"),
)
MOTORS = (("motor1", "M1"), ("motor2", "M2"))


@dataclass(frozen=True)
class WheelJoints:
    """One wheel of mobility/joint_states: M1 turns the steering, M2 the wheel. NaN is unknown."""

    angle: float  # rad, positive left
    speed: float  # rad/s, positive forward


class BoardBook:
    """Keeps the newest hw/<board>/state and hw/<board>/health of each board as the messages are,
    and for a board with loops (a wheel) its two joints of mobility/joint_states.

    forms: {board: BoardForm}.

    Example:
        book = BoardBook(forms)
        book.take_joints({"fl_steer": 0.1}, {"fl_drive": 2.0}, time.monotonic())
        book.lines("fl", time.monotonic())[0]  # "M1 steer      +5.7 deg"
    """

    def __init__(self, forms, stale_after=0.5):
        self._forms, self._stale_after = forms, stale_after
        self._state, self._health = {}, {}  # board: (message, time)
        self._joints, self._effort = {}, {}  # wheel: (WheelJoints or (steer, drive), time)
        self._arrivals = {board: deque() for board in forms}

    # -- what came ------------------------------------------------------------------------------
    def take_state(self, board, msg, now):
        self._state[board] = (msg, now)
        arrivals = self._arrivals[board]
        arrivals.append(now)
        while arrivals and arrivals[0] <= now - RATE_WINDOW:
            arrivals.popleft()

    def take_health(self, board, msg, now):
        self._health[board] = (msg, now)

    def take_joints(self, positions, velocities, now):
        """{joint: angle} and {joint: speed} of one mobility/joint_states."""
        for wheel in self._wheels():
            angle, speed = positions.get(f"{wheel}_steer"), velocities.get(f"{wheel}_drive")
            if angle is not None or speed is not None:
                values = (math.nan if v is None else v for v in (angle, speed))
                self._joints[wheel] = (WheelJoints(*values), now)

    def take_effort(self, efforts, now):
        """{joint: duty} of one mobility/effort_cmd, what the loops ask for."""
        for wheel in self._wheels():
            steer, drive = efforts.get(f"{wheel}_steer"), efforts.get(f"{wheel}_drive")
            if steer is not None and drive is not None:
                self._effort[wheel] = ((steer, drive), now)

    def _wheels(self):
        return (board for board, form in self._forms.items() if form.loops)

    # -- values ---------------------------------------------------------------------------------
    def value(self, board, field, now=None):
        """A field such as motor1.current, None when unknown (or older than stale_after at
        `now`)."""
        msg = self._fresh(self._state, board, now)
        for part in field.split("."):
            msg = getattr(msg, part, None)
        if not isinstance(msg, int | float) or not math.isfinite(msg):
            return None
        return None if isinstance(msg, int) and msg == NONE else msg

    def _fresh(self, kept, board, now):
        found, at = kept.get(board, (None, 0.0))
        return None if now is not None and now - at > self._stale_after else found

    def joints(self, wheel, now) -> WheelJoints | None:
        """The fresh joints of a wheel, or None."""
        return self._fresh(self._joints, wheel, now)

    def angle(self, wheel, now):
        """The fresh steering angle of a wheel, or None."""
        joints = self.joints(wheel, now)
        return None if joints is None or not math.isfinite(joints.angle) else joints.angle

    def problem(self, board):
        """Why the board takes no command, "" when it does."""
        if board not in self._health:
            return f"{board} is {HEARTBEAT_LOST}: start the boards process"
        health = self._health[board][0]
        if not health.ready:
            return f"{board} is not ready: {health.reason or 'no reason given'}"
        error = self.value(board, "axis_error")
        return f"{board} reports error 0x{int(error):x}" if error else ""

    def plots(self, board, now):
        """Up to two readings to draw, as (name, unit, value or None): the joints of a wheel, the
        encoder of each motor of another board."""
        if self._forms[board].loops:
            joints = self.joints(board, now) or WheelJoints(math.nan, math.nan)
            known = [v if math.isfinite(v) else None for v in (joints.angle, joints.speed)]
            angle = None if known[0] is None else math.degrees(known[0])
            return (("angle", "deg", angle), ("speed", "rad/s", known[1]))
        fields = {box.field for box in self._forms[board].boxes}
        return tuple(
            (f"{label} encoder", "count", self.value(board, f"{motor}.encoder.count", now))
            for motor, label in MOTORS
            if motor in fields
        )

    # -- text -----------------------------------------------------------------------------------
    def lines(self, board, now):
        """The text of a board, one value per line."""
        form = self._forms[board]
        lines = self._joint_lines(board, now) if form.loops else []
        if board not in self._state:
            return [*lines, "no board data", *self._board_lines(board)]
        msg, at = self._state[board]
        for motor, label in MOTORS:
            if hasattr(msg, motor):
                lines += self._motor_lines(board, motor, label)
        if not hasattr(msg, "motor1"):
            lines += [self._line(f, self._words(board, f, u)) for f, u in form.fields]
        rate = len([t for t in self._arrivals[board] if t > now - RATE_WINDOW]) / RATE_WINDOW
        old = "  OLD" if now - at > self._stale_after else ""
        lines.append(self._line("data", f"{rate:.0f} Hz, {now - at:.2f} s old{old}"))
        return [*lines, *self._board_lines(board)]

    @staticmethod
    def _line(name, words):
        return f"{name:<{WIDTH}} {words}"

    def _joint_lines(self, board, now):
        """Angle and speed, from mobility/joint_states."""
        joints = self.joints(board, now)
        if joints is None:
            return ["no joint states: every steering angle must be known (joints process)"]
        angle = f"{math.degrees(joints.angle):+.1f} deg" if math.isfinite(joints.angle) else "n/a"
        speed = f"{joints.speed:+.3f} rad/s" if math.isfinite(joints.speed) else "n/a"
        lines = [self._line("M1 steer", angle), self._line("M2 drive", speed)]
        effort = self._fresh(self._effort, board, now)
        if effort is not None:
            lines.append(self._line("loops", f"M1 {effort[0]:+.2f}  M2 {effort[1]:+.2f}"))
        return lines

    def _motor_lines(self, board, motor, label):
        """The raw values of one motor; one that the board never sends is left out."""
        lines = []
        for field, name, unit in MOTOR:
            value = self.value(board, f"{motor}.{field}")
            if value is not None:
                lines.append(self._line(f"{label} {name}", f"{value:g} {unit}"))
        ends = [self.value(board, f"{motor}.limit{n}") for n in (1, 2)]
        if any(ends) or motor == "motor1":
            words = {None: "n/a", 0: "free", 1: "LIMIT pressed"}
            text = ", ".join(f"{n} {words.get(end, end)}" for n, end in enumerate(ends, 1))
            lines.append(self._line(f"{label} switches", text))
        return lines

    def _words(self, board, field, unit):
        value = self.value(board, field)
        if value is None:
            return "n/a"
        if unit == "bits":
            return f"0x{int(value):x}" if value else "none"
        if field in WORDS:
            return f"{int(value)} {WORDS[field].get(int(value), '')}".strip()
        return f"{value:g} {unit}"

    def _board_lines(self, board):
        problem = self.problem(board)
        if problem:
            return [self._line("board", f"not ready: {problem.split(': ', 1)[-1]}")]
        health = self._health[board][0]
        delay = health.heartbeat_delay
        answer = f", answers in {delay * 1000:.0f} ms" if math.isfinite(delay) else ""
        lines = [self._line("board", f"ready{answer}")]
        if health.config_hash >= 0:
            words = f"hash 0x{health.config_hash:04x}  protocol {health.protocol_version}"
            lines.append(self._line("firmware", words))
        if health.flags:
            lines.append(self._line("flags", ", ".join(health.flags)))
        return lines
