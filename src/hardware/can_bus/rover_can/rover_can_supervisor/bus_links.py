"""The ROS clients of one bus: its driver's lifecycle services and its manager's control service."""

import threading

from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rover_msgs.srv import CanControl

TRANSITIONS = {
    "configure": Transition.TRANSITION_CONFIGURE,
    "activate": Transition.TRANSITION_ACTIVATE,
}
READY_WAIT = 2.0  # s a command waits for the manager's service to appear


class BusLinks:
    """GetState and ChangeState of one driver and CanControl of its manager.

    ask_state and change_state never block. control blocks until the manager answers, so it is
    called from a callback of a multi-threaded executor, never from the one that serves the answer.

    Example:
        links = BusLinks(node, watch, group)
        links.ask_state(lambda label: supervisor.take_driver_state("drive", label, now()))
    """

    def __init__(self, node, watch, group):
        self._state = node.create_client(GetState, watch.get_state_service, callback_group=group)
        self._change = node.create_client(
            ChangeState, watch.change_state_service, callback_group=group
        )
        self._control = node.create_client(CanControl, watch.control_service, callback_group=group)
        self._asking = False

    def ask_state(self, on_label):
        """Ask the driver for its lifecycle state; on_label(label) is called with its answer.

        Nothing is sent while the previous question is open or the service is absent.
        """
        if self._asking or not self._state.service_is_ready():
            return
        self._asking = True
        future = self._state.call_async(GetState.Request())
        future.add_done_callback(lambda done: self._answered(done, on_label))

    def change_state(self, step, on_done):
        """Ask the driver to `configure` or `activate`; on_done(success) when it answered."""
        if not self._change.service_is_ready():
            on_done(False)
            return
        request = ChangeState.Request()
        request.transition.id = TRANSITIONS[step]
        future = self._change.call_async(request)
        future.add_done_callback(lambda done: on_done(self._success(done)))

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

    def _answered(self, done, on_label):
        self._asking = False
        try:
            on_label(done.result().current_state.label)
        except Exception:
            return

    @staticmethod
    def _success(done):
        try:
            return bool(done.result().success)
        except Exception:
            return False
