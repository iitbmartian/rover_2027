"""The e-stop is heard from live and latched publishers."""

import time

import pytest
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.node.topic_names import ESTOP
from rover_node_kit.safety.estop_follower import EstopFollower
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
        EstopFollower(listener, heard.append, watchdog=False)
        with ros.running(listener):
            matched = 2 if qos is LATCHED else 1  # the latched one cannot match a live publisher
            wait_for(lambda: publisher.get_subscription_count() >= matched, 10, "subscriptions")
            if qos is not LATCHED:
                publisher.publish(Bool(data=True))
            wait_for(lambda: heard and heard[-1] is True, 10, "the e-stop")


def listener_with(timeout):
    from rclpy.parameter import Parameter

    overrides = [Parameter("estop_timeout", value=timeout)]
    listener, heard = Probe("listener", parameter_overrides=overrides), []
    EstopFollower(listener, heard.append)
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


def test_a_node_without_estop_timeout_stops_and_names_it(ros):
    listener = Probe("listener")
    with pytest.raises(ValueError, match="parameter estop_timeout is not set"):
        EstopFollower(listener, [].append, source="configs/mobility/nodes/steering.yaml")
    listener.destroy_node()


def test_estop_timeout_zero_ignores_silence(ros):
    listener, heard = listener_with(0.0)
    with ros.running(listener):
        time.sleep(1.0)
        assert heard == []


@pytest.mark.parametrize("step", [0.0, 5.0], ids=["paused simulator", "fast simulator"])
def test_the_silence_is_judged_on_wall_time_with_simulated_time(ros, step):
    from rclpy.parameter import Parameter
    from rclpy.time import Time
    from rosgraph_msgs.msg import Clock

    overrides = [Parameter(n, value=v) for n, v in (("estop_timeout", 0.5), ("use_sim_time", True))]
    listener, heard = Probe("listener", parameter_overrides=overrides), []
    EstopFollower(listener, heard.append)
    sender, now = Probe("sender"), [1.0]

    def tick():  # step simulated seconds every 50 ms, 0: no clock at all
        now[0] += step
        return Clock(clock=Time(nanoseconds=int(now[0] * 1e9)).to_msg())

    if step:
        sender.every(0.05, tick, Clock, "/clock")
    sender.every(0.1, lambda: Bool(data=False), Bool, ESTOP)
    with ros.running(sender), ros.running(listener):
        wait_for(lambda: heard and heard[-1] is False, 10, "the released e-stop")
        time.sleep(1.2)
        assert True not in heard  # a fast clock does not make a live e-stop look old
        sender.destroy_node()
        wait_for(lambda: heard[-1] is True, 10, "a stop for the missing messages")


def test_messages_that_return_after_a_silence_are_followed_again(ros):
    listener, heard = listener_with(0.5)
    sender = Probe("sender")
    publisher = sender.create_publisher(Bool, ESTOP, 10)
    with ros.running(sender), ros.running(listener):
        wait_for(lambda: heard and heard[-1] is True, 10, "a stop with no message at all")
        wait_for(publisher.get_subscription_count, 10, "the listener")
        publisher.publish(Bool(data=False))
        wait_for(lambda: heard[-1] is False, 10, "the released e-stop")
        wait_for(lambda: heard[-1] is True, 10, "a stop for the next silence")
