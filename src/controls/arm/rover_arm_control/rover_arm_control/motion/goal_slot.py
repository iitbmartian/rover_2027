"""An action server that runs one goal at a time, step by step from a node's timer."""

from rclpy.action import ActionServer, CancelResponse


class GoalSlot:
    """Takes a goal, lets the node work on it from its own timer, and answers when the node says so.

    An execute callback that waits for a motion would need a thread of its own, or keep the executor
    busy. So the callback runs at the end alone, to answer. A goal that comes while another one runs
    is answered at once, without success.

    Args:
        start: start(request) is called for a new goal. It may call finish at once.

    Example:
        slot = GoalSlot(node, ArmJointRun, "run_joint", node.on_goal)
        slot.active, slot.cancelled
        slot.feedback(remaining=1.2)
        slot.finish(True, "done")
    """

    def __init__(self, node, action, name, start):
        self._action, self._start = action, start
        self._goal = None  # the handle of the goal that runs
        self._server = ActionServer(
            node,
            action,
            name,
            execute_callback=None,  # notify_execute in _send brings its own
            handle_accepted_callback=self._accepted,
            cancel_callback=lambda _goal: CancelResponse.ACCEPT,
        )

    @property
    def active(self):
        """True while a goal runs."""
        return self._goal is not None

    @property
    def cancelled(self):
        """True when the client asked to cancel the goal that runs."""
        return self.active and self._goal.is_cancel_requested

    def feedback(self, **values):
        """Send the fields of the action's feedback."""
        if self.active:
            self._goal.publish_feedback(self._action.Feedback(**values))

    def finish(self, success, message, **values):
        """Answer the goal that runs. values: further fields of the action's result."""
        goal, self._goal = self._goal, None
        if goal is not None:
            self._send(goal, success, message, **values)

    def close(self):
        """Take the action off the graph. rclpy leaves it there when the node is destroyed, and the
        old node with it. A second call does nothing."""
        server, self._server = self._server, None
        if server is not None:
            server.destroy()

    def _accepted(self, goal):
        goal.executing()
        if self.active:
            self._send(goal, False, "another goal runs, cancel it first")
            return
        self._goal = goal
        self._start(goal.request)

    def _send(self, goal, success, message, **values):
        result = self._action.Result(success=success, message=message, **values)
        self._server.notify_execute(goal, lambda handle: self._end(handle, result))

    @staticmethod
    def _end(goal, result):
        """End the goal as its result says."""
        if result.success:
            goal.succeed()
        elif goal.is_cancel_requested:
            goal.canceled()
        else:
            goal.abort()
        return result
