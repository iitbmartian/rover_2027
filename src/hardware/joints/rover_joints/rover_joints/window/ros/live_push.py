"""Setting parameters on the running wheel_joints, so a saved value counts without a restart."""

from rcl_interfaces.msg import Parameter as ParameterMsg
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters

WAIT = 1.0  # s for the service to be found
ANSWER = 3.0  # s for the answer


class LivePush:
    """Sets {parameter name: value} on a node. Returns an empty string, or why it did not work.

    Example:
        push = LivePush(node, "wheel_joints")
        push({"sensors.fl.steer.magnet_zero": 500})
    """

    def __init__(self, node, target):
        self._node, self._target = node, target
        self._client = node.create_client(SetParameters, f"{target}/set_parameters")

    def __call__(self, values):
        if not self._client.wait_for_service(timeout_sec=WAIT):
            return f"{self._target} is not running"
        request = SetParameters.Request()
        request.parameters = [self._message(name, value) for name, value in values.items()]
        future = self._client.call_async(request)
        done = _wait(future, ANSWER)
        if not done:
            return f"{self._target} did not answer"
        refused = [r.reason for r in future.result().results if not r.successful]
        return "; ".join(sorted(set(refused)))

    @staticmethod
    def _message(name, value):
        parameter = ParameterValue()
        if isinstance(value, bool):
            parameter.type, parameter.bool_value = ParameterType.PARAMETER_BOOL, value
        elif isinstance(value, int):
            parameter.type, parameter.integer_value = ParameterType.PARAMETER_INTEGER, value
        elif isinstance(value, float):
            parameter.type, parameter.double_value = ParameterType.PARAMETER_DOUBLE, value
        else:
            parameter.type, parameter.string_value = ParameterType.PARAMETER_STRING, str(value)
        return ParameterMsg(name=name, value=parameter)


def _wait(future, seconds):
    """True when the future is done in time; the node spins on another thread."""
    import time

    end = time.monotonic() + seconds
    while not future.done() and time.monotonic() < end:
        time.sleep(0.01)
    return future.done()
