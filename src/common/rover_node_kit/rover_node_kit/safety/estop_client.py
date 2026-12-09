"""Ask the estop node of rover_safety to stop or release, and report the answer."""

from std_srvs.srv import SetBool

from rover_node_kit.node.topic_names import ESTOP_SRV


class EstopClient:
    """Calls the e-stop service without blocking. The answer goes to the log and to `on_answer`.

    The estop node decides, and a release closer than its hold-off to the last request is refused.
    The state itself comes from safety/estop (see EstopFollower), not from the answer.

    Example:
        client = EstopClient(node)
        client.stop()
        client.release()
        EstopClient(node, on_answer=lambda ok, message: print(ok, message))
    """

    def __init__(self, node, on_answer=None, service=ESTOP_SRV):
        self._node = node
        self._service = service
        self._on_answer = on_answer
        self._client = node.create_client(SetBool, service)

    def stop(self):
        """Ask for the stop."""
        self._ask(True)

    def release(self):
        """Ask for the release."""
        self._ask(False)

    def _ask(self, stop):
        wanted = "stop" if stop else "release"
        if not self._client.service_is_ready():
            self._report(False, f"no answer: {self._service} is not available", wanted)
            return
        future = self._client.call_async(SetBool.Request(data=stop))
        future.add_done_callback(lambda done: self._answered(done, wanted))

    def _answered(self, future, wanted):
        try:
            response = future.result()
        except Exception as error:  # a service that died mid call
            self._report(False, f"no answer: {error}", wanted)
            return
        self._report(response.success, response.message, wanted)

    def _report(self, success, message, wanted):
        log = self._node.get_logger()
        (log.info if success else log.warn)(f"e-stop {wanted}: {message}")
        if self._on_answer is not None:
            self._on_answer(success, message)
