"""The e-stop is heard from live and latched publishers."""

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
