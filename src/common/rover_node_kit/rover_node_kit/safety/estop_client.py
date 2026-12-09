"""Ask the estop node of rover_safety to stop or release, and report the answer."""

from rclpy.clock import Clock, ClockType
from std_srvs.srv import SetBool

from rover_node_kit.node.service_call import ServiceCall
from rover_node_kit.node.topic_names import ESTOP_SRV


class EstopClient:
    """Calls the e-stop service without blocking. The answer goes to the log and to `on_answer`.

    The estop node decides, and a release closer than its hold-off to the last request is refused.
    The state itself comes from safety/estop (see EstopFollower), not from the answer.

    A stop is never lost: when the service is not up, or dies before it answers, the stop is sent
    again on every tick of `retry_period` until it is answered or `stopped()` says the state topic
    shows the stop. While that lasts `stop_unsent` is true and `on_unsent(True)` has been called.
    A release is sent once. It is never retried, since a late release could free a rover that a
    person has stopped again meanwhile; a release asked for while a stop waits ends that wait.

    Example:
        client = EstopClient(node, retry_period=0.02)
        client.stop()
        client.release()
        EstopClient(node, 0.02, on_answer=lambda ok, message: print(ok, message),
                    on_unsent=lambda unsent: print("STOP NOT SENT" if unsent else "sent"))
    """

    def __init__(self, node, retry_period, on_answer=None, service=ESTOP_SRV, on_unsent=None):
        self._on_answer = on_answer
        self._on_unsent = on_unsent
        self._call = ServiceCall(node, SetBool, service, "e-stop", self._answered)
        self._client = self._call.client
        self._wanted = False  # a stop is asked for and not yet answered
        self._in_flight = False
        self._unsent = False
        node.create_timer(retry_period, self._retry, clock=Clock(clock_type=ClockType.STEADY_TIME))

    @property
    def stop_unsent(self):
        """True while a stop that was asked for has not reached the service."""
        return self._unsent

    def stop(self):
        """Ask for the stop, and again on every tick until it is answered."""
        self._wanted = True
        self._try(quiet=False)

    def release(self):
        """Ask for the release, once."""
        self._end_wait()
        self._call.send(SetBool.Request(data=False), "release")

    def stopped(self):
        """The state topic shows the stop: no request is needed any more."""
        self._end_wait()

    def _try(self, quiet):
        if self._in_flight:
            return
        sent = self._call.send(SetBool.Request(data=True), "stop", self._done, quiet)
        self._in_flight = sent
        self._set_unsent(not sent)

    def _retry(self):
        if self._wanted:
            self._try(quiet=True)

    def _done(self, answered):
        self._in_flight = False
        if answered:
            self._end_wait()
        elif self._wanted:
            self._set_unsent(True)

    def _end_wait(self):
        self._wanted = False
        self._set_unsent(False)

    def _set_unsent(self, unsent):
        if unsent != self._unsent:
            self._unsent = unsent
            if self._on_unsent is not None:
                self._on_unsent(unsent)

    def _answered(self, success, message):
        if self._on_answer is not None:
            self._on_answer(success, message)
