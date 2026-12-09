"""One call of a service that never blocks, whose answer is logged and passed on."""


class ServiceCall:
    """Calls a service without waiting. Each answer goes to the log and to `on_answer`.

    The e-stop client and the steer mode channel are both this with their own request. A call to
    a service that is not up is reported at once and sent nowhere.

    Example:
        call = ServiceCall(node, SetBool, "safety/estop_request", "e-stop")
        call.send(SetBool.Request(data=True), "stop")  # logs "e-stop stop: <the answer>"
        call.send(SetBool.Request(data=True), "stop", quiet=True)  # a retry: no word if it is down
    """

    def __init__(self, node, service_type, service, label, on_answer=None):
        self._node = node
        self._service = service
        self._label = label
        self._on_answer = on_answer
        self.client = node.create_client(service_type, service)

    def send(self, request, wanted, on_done=None, quiet=False):
        """Send `request`; True when it went out, False when the service is not up.

        wanted: what is asked, as the log names it. on_done(answered): called once the call ends,
        with False when the service died before it answered. quiet: say nothing when it is down.
        """
        if not self.client.service_is_ready():
            if not quiet:
                self._report(False, f"no answer: {self._service} is not available", wanted)
            return False
        future = self.client.call_async(request)
        future.add_done_callback(lambda done: self._answered(done, wanted, on_done))
        return True

    def _answered(self, future, wanted, on_done):
        try:
            response = future.result()
        except Exception as error:  # a service that died mid call
            self._report(False, f"no answer: {error}", wanted)
            if on_done is not None:
                on_done(False)
            return
        self._report(response.success, response.message, wanted)
        if on_done is not None:
            on_done(True)

    def _report(self, success, message, wanted):
        log = self._node.get_logger()
        text = f"{self._label} {wanted}: {message}"
        # one call site per severity: rclpy keeps one severity for each line that logs
        if success:
            log.info(text)
        else:
            log.warn(text)
        if self._on_answer is not None:
            self._on_answer(success, message)
