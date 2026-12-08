"""Release the e-stop as a person does. The rover starts stopped, so a check asks before it drives."""

import math
import time

from std_msgs.msg import Bool

from rover_test_utils.waiting import settle, wait_for

RETRY = 1.0  # s between two requests, longer than the estop node's hold-off
HEARD = 0.5  # s for every node of the stack to hear the release before a command follows


class EstopRelease:
    """Asks on mobility/estop_request until mobility/estop says released, and never again after.

    A node that something else spins: release = EstopRelease(node); release.wait(30.0)
    A script with its own loop: call release.step() until it returns True.
    """

    def __init__(self, node):
        self._released = False
        self._engaged = None  # what the estop node last said
        self._asked = -math.inf
        self._request = node.create_publisher(Bool, "mobility/estop_request", 10)
        node.create_subscription(Bool, "mobility/estop", self._heard, 10)

    @property
    def released(self):
        return self._released

    def _heard(self, msg):
        self._engaged = bool(msg.data)
        self._released = self._released or (not msg.data and self._asked > -math.inf)

    def step(self):
        """One try. True once the e-stop is released."""
        if self._engaged is False:
            self._released = True
        waited = time.monotonic() - self._asked >= RETRY
        listening = self._request.get_subscription_count() > 0
        if not self._released and self._engaged and waited and listening:
            self._asked = time.monotonic()
            self._request.publish(Bool(data=False))
        return self._released

    def wait(self, timeout):
        wait_for(self.step, timeout, "the e-stop to be released")
        settle(HEARD)
