"""The ROS clients of one bus: its driver's lifecycle services and its manager's control service."""

import threading
import time

from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rover_msgs.srv import CanControl

from rover_can_supervisor.open_call import OpenCall

TRANSITIONS = {
    "configure": Transition.TRANSITION_CONFIGURE,
    "activate": Transition.TRANSITION_ACTIVATE,
}
READY_WAIT = 2.0  # s a command waits for the manager's service to appear
ASK_LIMIT = 2.0  # s a GetState request stays open: one sent as the service appears can be lost
CHANGE_LIMIT = 10.0  # s a ChangeState request stays open, longer than any transition takes


class BusLinks:
    """GetState and ChangeState of one driver and CanControl of its manager.

    ask_state and change_state never block. A request that gets no answer is dropped by expire,
    and the caller hears a failure, so one lost in discovery does not stop the driver from being
    asked again. control blocks until the manager answers, so it is called from a callback of a
    multi-threaded executor, never from the one that serves the answer.

    Example:
        links = BusLinks(node, watch, group)
        links.expire()
        links.ask_state(lambda label: supervisor.take_driver_state("drive", label, now()))
    """

    def __init__(self, node, watch, group):
        self._state = node.create_client(GetState, watch.get_state_service, callback_group=group)
        self._change = node.create_client(
            ChangeState, watch.change_state_service, callback_group=group
        )
        self._control = node.create_client(CanControl, watch.control_service, callback_group=group)
        self._asking = OpenCall(ASK_LIMIT)
        self._changing = OpenCall(CHANGE_LIMIT)

    def expire(self):
        """Drops the requests that stayed open too long; call it before each ask_state."""
        now = time.monotonic()
        self._asking.expire(now)
        self._changing.expire(now)

    def ask_state(self, on_label):
        """Ask the driver for its lifecycle state; on_label(label) is called with its answer.

        Nothing is sent while the previous question is open or the service is absent.
        """
        if self._asking.is_open or not self._state.service_is_ready():
            return
        future = self._state.call_async(GetState.Request())
        self._asking.start(future, time.monotonic(), lambda late: self._drop(self._state, late))
        future.add_done_callback(lambda done: self._answered(done, on_label))

    def change_state(self, step, on_done):
        """Ask the driver to `configure` or `activate`; on_done(success) when it answered, or
        on_done(False) when it did not within CHANGE_LIMIT."""
        if not self._change.service_is_ready():
            on_done(False)
            return
        request = ChangeState.Request()
        request.transition.id = TRANSITIONS[step]
        future = self._change.call_async(request)

        def lapsed(late):
            self._drop(self._change, late)
            on_done(False)

        self._changing.start(future, time.monotonic(), lapsed)
        future.add_done_callback(lambda done: self._changed(done, on_done))

    def control(self, action, boards, timeout):
        """Forward a command to the manager; returns (success, its message)."""
        if not self._control.wait_for_service(timeout_sec=READY_WAIT):
            return False, "the manager does not answer"
        finished = threading.Event()
        future = self._control.call_async(CanControl.Request(action=action, boards=list(boards)))
        future.add_done_callback(lambda _: finished.set())
        if not finished.wait(timeout):
            future.cancel()
            return False, f"the manager gave no answer in {timeout:.0f} s"
        result = future.result()
        return result.success, result.message

    @staticmethod
    def _drop(client, future):
        """Forget a request that got no answer, so its late answer finds no one waiting."""
        try:
            client.remove_pending_request(future)
        except Exception:
            return

    def _answered(self, done, on_label):
        if not self._asking.finish(done):
            return
        try:
            on_label(done.result().current_state.label)
        except Exception:
            return

    def _changed(self, done, on_done):
        if self._changing.finish(done):
            on_done(self._success(done))

    @staticmethod
    def _success(done):
        try:
            return bool(done.result().success)
        except Exception:
            return False
