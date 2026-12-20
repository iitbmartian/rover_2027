"""One motor of a board, turned through the action bench/run of rover_bench."""

import math
import threading
import time
from functools import partial

from rclpy.action import ActionClient
from rover_msgs.action import BenchRun

SERVER_WAIT = 3.0  # s for the Bench to be found
STOP_WAIT = 1.5  # s for the Bench to confirm the stop
POLL = 0.02  # s


class BenchMotor:
    """Keeps a motor turning with runs of `hold` seconds, each asked for when half of the one before
    is over. A calibration that ends, hangs or loses the network therefore stops its motor within
    `hold`. The node has to spin on another thread.

    Example:
        motor = BenchMotor(node, "bench/run", hold=2.0)
        motor.start("fr", 1, duty=0.2)
        while not motor.step():  # empty while it turns, else why the Bench ended it
            time.sleep(0.02)
        motor.stop()
    """

    def __init__(self, node, action, hold, clock=time.monotonic):
        self._client = ActionClient(node, BenchRun, action)
        self._action, self._hold, self._clock = action, hold, clock
        self._lock = threading.RLock()  # the answers arrive on the spinning thread
        self._goal = None  # what is asked for, None while the motor is to stand
        self._newest = 0  # the number of the newest request
        self._open = {}  # number -> goal handle, None until the Bench answered
        self._ended = ""
        self._renew_at = 0.0

    def start(self, board, motor, duty):
        """Turn one motor of `board` with this raw duty; the other motor stands. RuntimeError when
        no Bench runs."""
        if not self._client.wait_for_server(timeout_sec=SERVER_WAIT):
            raise RuntimeError(f"{self._action} is not served: start the hardware and its Bench")
        goal = BenchRun.Goal(board=board, seconds=float(self._hold), input_velocity=math.nan)
        goal.motor1_duty = float(duty) if motor == 1 else 0.0
        goal.motor2_duty = float(duty) if motor == 2 else 0.0
        with self._lock:
            self._goal, self._ended = goal, ""
            self._ask()

    def step(self):
        """Ask again when it is time. Returns why the Bench ended the run, empty while it turns."""
        with self._lock:
            if self._goal is not None and not self._ended and self._clock() >= self._renew_at:
                self._ask()
            return self._ended

    def stop(self):
        """Stop the motor, and wait until the Bench says so."""
        with self._lock:
            self._goal = None
            handles = [handle for handle in self._open.values() if handle is not None]
        for handle in handles:
            handle.cancel_goal_async()
        latest = self._clock() + STOP_WAIT
        while self._open and self._clock() < latest:
            time.sleep(POLL)

    def _ask(self):
        self._newest += 1
        self._open[self._newest] = None
        self._renew_at = self._clock() + self._hold / 2.0
        answer = self._client.send_goal_async(self._goal)
        answer.add_done_callback(partial(self._answered, self._newest))

    def _answered(self, number, answer):
        handle = answer.result()
        with self._lock:
            if not handle.accepted:
                self._close(number, "the Bench refused the run")
                return
            self._open[number] = handle
            wanted = self._goal is not None
        handle.get_result_async().add_done_callback(partial(self._finished, number))
        if not wanted:  # stopped while the request was on its way
            handle.cancel_goal_async()

    def _finished(self, number, answer):
        result = answer.result().result
        with self._lock:
            self._close(number, result.reason or result.outcome)

    def _close(self, number, why):
        self._open.pop(number, None)
        if number == self._newest and self._goal is not None:
            self._ended = why  # an older run ends because the newer one replaced it
