"""The software e-stop topic, std_msgs/Bool on safety/estop."""

import math
import time

from rclpy.clock import Clock, ClockType
from rclpy.event_handler import SubscriptionEventCallbacks
from std_msgs.msg import Bool

from rover_node_kit.node.parameters import RequiredSettings
from rover_node_kit.node.qos import LATCHED, STATE_SUB
from rover_node_kit.node.topic_names import ESTOP


class EstopFollower:
    """Calls callback(engaged) for live changes, and for a latched e-stop sent before the start.

    Two subscriptions, because a latched one alone never hears a publisher that is not latched,
    and a live one alone misses what was sent before. A latched publisher that has gone away
    cannot be heard.

    The node's parameter estop_timeout (s, 0 = off, no value in code): that long without an e-stop
    message counts as engaged, so a dead or frozen estop node stops the rover. It is published at
    2 Hz, so use 1 or more when on. A node without it stops, naming `source`, the file it belongs
    in. The age and the check run on wall time, also in a node on simulated time, so a slow,
    paused or fast simulator changes neither. watchdog=False leaves the parameter out, for a node
    that only shows the state.

    Example:
        EstopFollower(node, node.on_estop)
    """

    def __init__(self, node, callback, watchdog=True, topic=ESTOP, source="its parameter files"):
        timeout = float(RequiredSettings(node, source).read("estop_timeout")) if watchdog else 0.0
        if not (math.isfinite(timeout) and timeout >= 0.0):
            raise ValueError("parameter estop_timeout must be 0 (off) or above, in seconds")
        self._node = node
        self._callback = callback
        self._timeout = timeout
        self._last = time.monotonic()
        self._silent = False
        node.create_subscription(Bool, topic, self._heard, STATE_SUB)
        # a live only publisher cannot feed the latched one, which is expected, not worth a warning
        quiet = SubscriptionEventCallbacks(use_default_callbacks=False)
        node.create_subscription(Bool, topic, self._heard, LATCHED, event_callbacks=quiet)
        if timeout > 0.0:
            steady = Clock(clock_type=ClockType.STEADY_TIME)
            node.create_timer(timeout / 4.0, self._check, clock=steady)

    def _heard(self, msg):
        self._last = time.monotonic()
        self._silent = False
        self._callback(bool(msg.data))

    def _check(self):
        if not self._silent and time.monotonic() - self._last > self._timeout:
            self._silent = True
            self._node.get_logger().warn(
                f"no e-stop message for {self._timeout} s, counted as engaged"
            )
            self._callback(True)
