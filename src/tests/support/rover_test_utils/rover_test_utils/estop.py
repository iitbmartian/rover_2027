"""Release the e-stop as a person does. It starts released, so a check sends the neutral."""

import math
import time

from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Bool
from std_srvs.srv import SetBool

from rover_test_utils.waiting import settle, wait_for

RETRY = 1.0  # s between two requests, longer than the estop node's hold-off
HEARD = 0.5  # s for every node of the stack to hear the release before the stick goes to neutral
SENT = 0.1  # s for the neutral to arrive before a command follows


class EstopRelease:
    """Calls safety/estop_request until safety/estop says released, and never again after.

    The drive then waits for a zero command, as from an operator with the stick in neutral, so one
    is sent on cmd_vel.

    A node that something else spins: release = EstopRelease(node); release.wait(30.0)
    A script with its own loop: call release.step() until it returns True.
    """

    def __init__(self, node):
        self._released = False
        self._engaged = None  # what the estop node last said
        self._asked = -math.inf
        self._since = None  # when the release was first seen
        self._request = node.create_client(SetBool, "safety/estop_request")
        node.create_subscription(Bool, "safety/estop", self._heard, 10)
        self._neutral = node.create_publisher(TwistStamped, "cmd_vel", 10)

    @property
    def released(self):
        return self._released

    def _heard(self, msg):
        self._engaged = bool(msg.data)

    def step(self):
        """One try. True once the e-stop is released and the neutral is sent."""
        if self._released:
            return True
        if self._engaged is False:
            self._since = self._since or time.monotonic()
            if time.monotonic() - self._since >= HEARD:
                self._neutral.publish(TwistStamped())
                self._released = True
            return self._released
        waited = time.monotonic() - self._asked >= RETRY
        listening = self._request.service_is_ready()
        if self._engaged and waited and listening:
            self._asked = time.monotonic()
            self._request.call_async(SetBool.Request(data=False))
        return self._released

    def wait(self, timeout):
        wait_for(self.step, timeout, "the e-stop to be released")
        settle(SENT)
