"""Move the pan and tilt servos of all boards without a large step. No rclpy.

A large single PWM step draws a current spike that reboots the board. So every move asks the board
where the servo is and walks from there in small steps. Nothing is assumed about the position.
"""

import math
import threading
import time
from dataclasses import dataclass

from rover_cameras.servo.board import BoardError

SERVOS = {1: "pan", 2: "tilt"}
# degrees. A property of the board's power supply, so a parameter may only go below it
LARGEST_SAFE_STEP = 5


@dataclass(frozen=True)
class Jog:
    """How a jog ended: the angle is the last one the board confirmed, None when unknown."""

    success: bool
    angle: int | None
    message: str


class ServoRig:
    """One lock per board: a silent board holds up its own jogs and nobody else's. A jog for a
    busy board is refused at once, so held keys cannot queue up behind a dead one."""

    def __init__(self, boards, max_step, step_delay, sleep=time.sleep):
        if not 1 <= max_step <= LARGEST_SAFE_STEP:
            raise ValueError(f"max_step_deg must be 1 to {LARGEST_SAFE_STEP}, got {max_step}")
        self.boards = boards
        self.max_step, self.step_delay, self._sleep = max_step, step_delay, sleep
        self._locks = {name: threading.Lock() for name in boards}

    def read(self, camera, servo):
        """The angle in degrees, None when the board does not say."""
        with self._locks[camera]:
            try:
                return self.boards[camera].angle(servo)
            except BoardError:
                return None

    def jog(self, camera, servo, delta, stopped=lambda: False, on_step=lambda angle: None):
        """Turn servo of camera by delta degrees, stopping early when stopped() turns true."""
        if camera not in self.boards:
            return Jog(False, None, f"unknown camera '{camera}'")
        if servo not in SERVOS:
            return Jog(False, None, f"servo must be 1 (pan) or 2 (tilt), got {servo}")
        if not math.isfinite(delta):
            return Jog(False, None, "delta is not a number")
        if stopped():
            return Jog(False, None, "refused: the e-stop is engaged")
        if not self._locks[camera].acquire(blocking=False):
            return Jog(False, None, f"{camera} is still moving")
        try:
            return self._walk(self.boards[camera], servo, delta, stopped, on_step)
        finally:
            self._locks[camera].release()

    def _walk(self, board, servo, delta, stopped, on_step):
        angle = None
        try:
            angle = board.angle(servo)
            target = max(0, min(180, round(angle + delta)))
            while angle != target:
                if stopped():
                    return Jog(False, angle, "stopped: the e-stop is engaged")
                step = max(-self.max_step, min(self.max_step, target - angle))
                board.move(servo, angle + step)
                angle += step
                on_step(angle)
                if angle != target:
                    self._sleep(self.step_delay)
        except BoardError as error:
            return Jog(False, angle, str(error))
        return Jog(True, angle, "ok")
