"""The e-stop is heard from live and latched publishers."""

import time

import pytest
from rover_ros_utils.estop import subscribe_estop
from rover_ros_utils.qos import LATCHED
from rover_ros_utils.topics import ESTOP
from rover_test_utils import Probe, wait_for
from std_msgs.msg import Bool

pytestmark = pytest.mark.ros


@pytest.mark.parametrize("qos", [10, LATCHED])
def test_the_estop_is_heard_from_live_and_latched_publishers(ros, qos):
    sender = Probe("sender")
    publisher = sender.create_publisher(Bool, ESTOP, qos)
    with ros.running(sender):
        if qos is LATCHED:
            publisher.publish(Bool(data=True))  # before anyone listens
        listener, heard = Probe("listener"), []
        subscribe_estop(listener, heard.append)
        with ros.running(listener):
            matched = 2 if qos is LATCHED else 1  # the latched one cannot match a live publisher
            wait_for(lambda: publisher.get_subscription_count() >= matched, 10, "subscriptions")
            if qos is not LATCHED:
                publisher.publish(Bool(data=True))
            wait_for(lambda: heard and heard[-1] is True, 10, "the e-stop")


def listener_with(timeout):
    from rclpy.parameter import Parameter

    overrides = [] if timeout is None else [Parameter("estop_timeout", value=timeout)]
    listener, heard = Probe("listener", parameter_overrides=overrides), []
    subscribe_estop(listener, heard.append)
    return listener, heard


def test_a_silent_estop_counts_as_engaged_after_estop_timeout(ros):
    sender = Probe("sender")
    sender.every(0.1, lambda: Bool(data=False), Bool, ESTOP)
    listener, heard = listener_with(0.5)
    with ros.running(sender), ros.running(listener):
        wait_for(lambda: heard and heard[-1] is False, 10, "the released e-stop")
        time.sleep(0.8)
        assert True not in heard  # the messages keep coming
        sender.destroy_node()  # the e-stop program is gone or frozen
        wait_for(lambda: heard[-1] is True, 10, "a stop for the missing messages")


def test_estop_timeout_zero_ignores_silence(ros):
    listener, heard = listener_with(None)  # the default is 0
    with ros.running(listener):
        time.sleep(1.0)
        assert heard == []
