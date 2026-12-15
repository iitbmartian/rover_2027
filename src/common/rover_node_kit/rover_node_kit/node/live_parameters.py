"""A node's live and restart parameters on rclpy: the table checks a change as a whole, live values
go to apply at once, restart values start the burst."""

from rcl_interfaces.msg import SetParametersResult

from rover_node_kit.node.live_changes import RestartBurst
from rover_node_kit.node.parameters import NodeParameters


class TimerPort:
    """The timers of a node, as RestartBurst starts them."""

    def __init__(self, node):
        self._node = node

    def start(self, delay, callback):
        """A timer of `delay` seconds."""
        return self._node.create_timer(delay, callback)

    def reset(self, timer, delay):
        """Arm the timer again with a new delay."""
        timer.timer_period_ns = int(delay * 1e9)
        timer.reset()

    @staticmethod
    def cancel(timer):
        """End the timer until it is reset."""
        timer.cancel()


class LiveParameters:
    """Takes the changes of a node's parameters. The node declares its parameters first.

    apply(values) gets {name: value} of the live values that changed, after they are set.
    restart() runs once, `restart_delay` seconds after the first change of a restart value.

    Example:
        live = LiveParameters(self, table, self._apply, self._restart, delay=0.5)
        live.set_delay(float(self.get_parameter("restart_delay").value))
    """

    def __init__(self, node, table, apply, restart, delay):
        self._node, self._table, self._apply = node, table, apply
        self._burst = RestartBurst(delay, TimerPort(node), restart)
        self._known = self._current()
        node.add_on_set_parameters_callback(self._validate)
        node.add_post_set_parameters_callback(self._take)

    def set_delay(self, seconds):
        """The delay of the next restart."""
        self._burst.delay = seconds

    def _current(self):
        have = NodeParameters.group(self._node, "")
        return {name: value for name, value in have.items() if name in self._table.rows}

    def _validate(self, parameters):
        changed = {p.name: p.value for p in parameters}
        why = self._table.refusal(changed, self._current())
        return SetParametersResult(successful=not why, reason=why)

    def _take(self, parameters):
        changed = {p.name: p.value for p in parameters if p.name in self._table.rows}
        live, restart = self._table.split(changed, self._known)
        self._known.update(changed)
        if live:
            self._apply(live)
        if restart:
            self._burst.request()
