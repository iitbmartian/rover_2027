"""Reads and sets the parameters of running nodes over the standard ROS services."""

import threading

from rcl_interfaces.msg import ParameterType
from rclpy.parameter import Parameter, parameter_value_to_python
from rclpy.parameter_client import AsyncParameterClient
from rover_node_kit.node.live_changes import NOT_OURS, START_ONLY

from params.live_params import ABSENT, APPLIED, REFUSED, RESTART, Answer

STARTED = "read at start"  # older nodes: "parameter x is only read at start"


class ParamClient:
    """Talks to the nodes through `node`, whose callbacks another thread runs.

    lock is held around calls into rclpy when that thread needs it.

    Example:
        ParamClient(node).send("wheel_controller", {"steer.kp": 3.0})
    """

    def __init__(self, node, lock=None, timeout=2.0):
        self._node, self._lock, self._timeout = node, lock or threading.RLock(), timeout
        self._clients = {}

    def running(self):
        """The names of the nodes that run now."""
        with self._lock:
            return self._node.get_node_names()

    def _client(self, name):
        """The client of a running node, None when there is none."""
        with self._lock:
            if name not in self._node.get_node_names():
                return None  # at once: most files are shared by nodes that do not all run
            if name not in self._clients:
                self._clients[name] = AsyncParameterClient(self._node, name)
            client = self._clients[name]
        return client if client.wait_for_services(timeout_sec=0.5) else None

    def _ask(self, call, *given):
        """The reply of a service call, None when none comes in time."""
        answered = threading.Event()
        with self._lock:
            future = call(*given)
        future.add_done_callback(lambda _: answered.set())
        return future.result() if answered.wait(self._timeout) else None

    def _types(self, name, names):
        """{parameter: ParameterValue} of those the node has; None when it does not run."""
        client = self._client(name)
        reply = self._ask(client.get_parameters, names) if client else None
        if reply is None:
            return None
        values = list(reply.values)
        if len(values) != len(names):  # a node that refuses undeclared names answers with nothing
            listed = self._ask(client.list_parameters, None, 0)
            have = [n for n in names if listed and n in listed.result.names]
            reply = self._ask(client.get_parameters, have) if have else None
            names, values = have, list(reply.values) if reply else []
        pairs = zip(names, values, strict=False)
        return {n: v for n, v in pairs if v.type != ParameterType.PARAMETER_NOT_SET}

    def read(self, name, names):
        """{parameter: value} of those the node has; None when it does not run."""
        found = self._types(name, names)
        return None if found is None else {n: self._plain(v) for n, v in found.items()}

    @staticmethod
    def _plain(value):
        plain = parameter_value_to_python(value)
        return plain if isinstance(plain, str) or not hasattr(plain, "__iter__") else list(plain)

    def send(self, name, values):
        """{parameter: Answer}. Values a node applies together are sent together; when the group is
        refused each is tried alone, so one bad value names itself and the good ones go in."""
        have = self._types(name, list(values))
        if have is None:
            return {n: Answer(ABSENT, f"{name} does not run") for n in values}
        wanted = {n: self._typed(n, v, have[n].type) for n, v in values.items() if n in have}
        # a gain group that the node does not have yet, as fl_drive.kp: the node judges the name
        wanted.update({n: Parameter(n, value=v) for n, v in values.items() if n not in have})
        if not wanted:
            return {}
        answer = self._set(name, list(wanted.values()))
        if answer.result == APPLIED or len(wanted) == 1:
            answers = dict.fromkeys(wanted, answer)
        else:
            answers = {n: self._set(name, [p]) for n, p in wanted.items()}
        return {n: a for n, a in answers.items() if a.result}

    @staticmethod
    def _typed(name, value, kind):
        """A whole number written for a float parameter (kp: 3) is sent as a float."""
        whole = isinstance(value, int) and not isinstance(value, bool)
        if kind == ParameterType.PARAMETER_DOUBLE and whole:
            value = float(value)
        return Parameter(name, value=value)

    def _set(self, name, parameters):
        client = self._client(name)
        reply = self._ask(client.set_parameters_atomically, parameters) if client else None
        if reply is None:
            return Answer(REFUSED, f"{name} did not answer, the value may or may not be set")
        result = reply.result
        if result.successful:
            return Answer(APPLIED)
        if NOT_OURS in result.reason or "not declared" in result.reason:
            return Answer("")  # a shared file holds values of other nodes too
        restart = START_ONLY in result.reason or STARTED in result.reason
        return Answer(RESTART if restart else REFUSED, result.reason)
