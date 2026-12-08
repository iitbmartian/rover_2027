"""The software e-stop topic, std_msgs/Bool on mobility/estop."""

import math
import time

from rclpy.clock import Clock, ClockType
from rclpy.event_handler import SubscriptionEventCallbacks
from std_msgs.msg import Bool

from rover_ros_utils.params import param
from rover_ros_utils.qos import LATCHED
from rover_ros_utils.topics import ESTOP, STATE_SUB


def subscribe_estop(node, callback, watchdog=True):
    """Call callback(engaged) for live changes, and for a latched e-stop sent before the start.

    Two subscriptions, because a latched one alone never hears a publisher that is not latched,
    and a live one alone misses what was sent before. A latched publisher that has gone away
    cannot be heard.

    The node's parameter estop_timeout (s, default 1.5, 0 = off): that long without an e-stop message
    counts as engaged, so a dead or frozen estop node stops the rover. It is published at 2 Hz,
    so use 1 or more when on. The age and the check run on wall time, also in a node on simulated time, so a
    slow, paused or fast simulator changes neither. watchdog=False leaves the parameter out, for a node that only shows the state.
    """
    timeout = float(param(node, "estop_timeout", 1.5)) if watchdog else 0.0
    if not (math.isfinite(timeout) and timeout >= 0.0):
        raise ValueError("parameter estop_timeout must be 0 (off) or above, in seconds")
    last = [time.monotonic()]
    silent = [False]

    def heard(msg):
        last[0] = time.monotonic()
        silent[0] = False
        callback(bool(msg.data))

    node.create_subscription(Bool, ESTOP, heard, STATE_SUB)
    # a live only publisher cannot feed the latched one, which is expected and not worth a warning
    quiet = SubscriptionEventCallbacks(use_default_callbacks=False)
    node.create_subscription(Bool, ESTOP, heard, LATCHED, event_callbacks=quiet)

    if timeout > 0.0:

        def check():
            if not silent[0] and time.monotonic() - last[0] > timeout:
                silent[0] = True
                node.get_logger().warn(f"no e-stop message for {timeout} s, counted as engaged")
                callback(True)

        node.create_timer(timeout / 4.0, check, clock=Clock(clock_type=ClockType.STEADY_TIME))
