from rover_msgs.srv import SetSteerMode


class ChoiceChannel:
    """Asks the drive for a named choice such as a steering mode, through a service. The answer
    goes to the log and to `on_answer`. The mode in use comes from mobility/steer_mode, not from
    the answer.

    Example:
        ChoiceChannel(node, "mobility/set_steer_mode").choose("crab")
    """

    def __init__(self, node, service, on_answer=None):
        self._node = node
        self._service = service
        self._on_answer = on_answer
        self._client = node.create_client(SetSteerMode, service)

    def choose(self, name):
        """Ask for the choice. Never blocks."""
        if not self._client.service_is_ready():
            self._report(False, f"no answer: {self._service} is not available", name)
            return
        future = self._client.call_async(SetSteerMode.Request(mode=name))
        future.add_done_callback(lambda done: self._answered(done, name))

    def stop(self):
        """A choice moves nothing."""

    def _answered(self, future, name):
        try:
            response = future.result()
        except Exception as error:  # a service that died mid call
            self._report(False, f"no answer: {error}", name)
            return
        self._report(response.success, response.message, name)

    def _report(self, success, message, name):
        log = self._node.get_logger()
        (log.info if success else log.warn)(f"steer mode {name}: {message}")
        if self._on_answer is not None:
            self._on_answer(success, message)
