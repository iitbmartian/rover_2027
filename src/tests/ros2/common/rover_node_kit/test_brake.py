"""The brake is heard from live and latched publishers."""

import time

import pytest
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.node.topic_names import BRAKE
from rover_node_kit.safety.brake_follower import BrakeFollower
from rover_test_utils import Probe, wait_for
from std_msgs.msg import Bool

pytestmark = pytest.mark.ros


@pytest.mark.parametrize("qos", [10, LATCHED])
def test_the_brake_is_heard_from_live_and_latched_publishers(ros, qos):
    sender = Probe("sender")
    publisher = sender.create_publisher(Bool, BRAKE, qos)
    with ros.running(sender):
        if qos is LATCHED:
            publisher.publish(Bool(data=True))  # before anyone listens
        listener, heard = Probe("listener"), []
        BrakeFollower(listener, heard.append)
        with ros.running(listener):
            matched = 2 if qos is LATCHED else 1  # the latched one cannot match a live publisher
            wait_for(lambda: publisher.get_subscription_count() >= matched, 10, "subscriptions")
            if qos is not LATCHED:
                publisher.publish(Bool(data=True))
            wait_for(lambda: heard and heard[-1] is True, 10, "the brake")


def test_silence_keeps_the_last_state_heard(ros):
    """Only a person engages the brake: a brake program that is gone or frozen engages nothing."""
    sender = Probe("sender")
    sender.every(0.1, lambda: Bool(data=False), Bool, BRAKE)
    listener, heard = Probe("listener"), []
    BrakeFollower(listener, heard.append)
    with ros.running(sender), ros.running(listener):
        wait_for(lambda: heard and heard[-1] is False, 10, "the released brake")
        sender.destroy_node()  # the brake program is gone or frozen
        time.sleep(1.0)
        assert True not in heard


def test_no_message_at_all_engages_nothing(ros):
    listener, heard = Probe("listener"), []
    BrakeFollower(listener, heard.append)
    with ros.running(listener):
        time.sleep(1.0)
        assert heard == []


def test_a_brake_and_its_release_are_followed(ros):
    listener, heard = Probe("listener"), []
    BrakeFollower(listener, heard.append)
    sender = Probe("sender")
    publisher = sender.create_publisher(Bool, BRAKE, 10)
    with ros.running(sender), ros.running(listener):
        wait_for(publisher.get_subscription_count, 10, "the listener")
        publisher.publish(Bool(data=True))
        wait_for(lambda: heard and heard[-1] is True, 10, "the brake")
        publisher.publish(Bool(data=False))
        wait_for(lambda: heard[-1] is False, 10, "the released brake")
