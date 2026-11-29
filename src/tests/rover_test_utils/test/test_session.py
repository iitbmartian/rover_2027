import signal
import sys
import time

import pytest
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from rover_test_utils import NodeProcess, Probe, assert_clean_exit, wait_for
from rover_test_utils.clock import ClockPublisher
from std_msgs.msg import String
from std_srvs.srv import Trigger

SLEEPER = "import time\nprint('up', flush=True)\ntime.sleep(60)\n"
STUBBORN = (
    "import signal, time\n"
    "signal.signal(signal.SIGINT, signal.SIG_IGN)\n"
    "print('up', flush=True)\n"
    "time.sleep(60)\n"
)


@pytest.mark.ros
def test_a_probe_records_what_another_node_publishes(ros):
    sender, receiver = Probe("sender"), Probe("receiver")
    sender.every(0.05, lambda: String(data="hi"), String, "greeting")
    receiver.listen("greeting", String)
    with ros.running(sender, receiver):
        got = receiver.wait_for_messages("greeting", n=3, timeout=5)
    assert got[0].data == "hi"


@pytest.mark.ros
def test_the_clock_publisher_advances_simulated_time(ros):
    listener = Probe("clock_listener")
    listener.listen("/clock", Clock)
    with ros.running(listener, ClockPublisher(rate_hz=50, factor=2.0)):
        wait_for(lambda: listener.count("/clock") >= 20, 5, "20 clock messages")
        stamps = [m.clock.sec + m.clock.nanosec * 1e-9 for m in listener.messages("/clock")]
    assert stamps == sorted(stamps)
    assert stamps[-1] > stamps[0]


@pytest.mark.unit
def test_node_process_stops_on_sigint():
    proc = NodeProcess([sys.executable, "-c", SLEEPER])
    wait_for(lambda: "up" in proc.output(), 5, "the process to start")
    proc.stop(signal.SIGINT)
    assert not proc.alive()


@pytest.mark.unit
def test_node_process_reports_a_process_that_ignores_the_signal():
    proc = NodeProcess([sys.executable, "-c", STUBBORN])
    wait_for(lambda: "up" in proc.output(), 5, "the process to start")
    with pytest.raises(AssertionError, match="ignored"):
        proc.stop(signal.SIGINT, timeout=1.0)


@pytest.mark.unit
def test_leaving_the_with_block_kills_the_process():
    with NodeProcess([sys.executable, "-c", SLEEPER]) as proc:
        wait_for(lambda: "up" in proc.output(), 5, "the process to start")
    assert not proc.alive()


@pytest.mark.unit
def test_assert_clean_exit_rejects_a_traceback():
    assert_clean_exit(0, "all fine")
    with pytest.raises(AssertionError):
        assert_clean_exit(0, "Traceback (most recent call last)")
    with pytest.raises(AssertionError):
        assert_clean_exit(1, "")


class SlowListener(Node):
    """Handles a message slowly, and uses a client at the end, as a node under test may."""

    def __init__(self):
        super().__init__("slow_listener")
        self.client = self.create_client(Trigger, "no_such_service")
        self.create_subscription(String, "poke", self.on_poke, 10)

    def on_poke(self, msg):
        time.sleep(0.02)
        self.client.service_is_ready()


@pytest.mark.ros
def test_removing_a_node_inside_a_callback_does_not_break_the_session(ros):
    # the test leaves the with block while the node is still handling the message it was sent
    for _ in range(40):
        sender = Probe("poker")
        pub = sender.create_publisher(String, "poke", 10)
        with ros.running(SlowListener(), sender):
            wait_for(lambda p=pub: p.get_subscription_count() > 0, 5, "the listener")
            pub.publish(String(data="go"))
            time.sleep(0.005)
    probe_a, probe_b = Probe("after_a"), Probe("after_b")
    probe_a.every(0.02, lambda: String(data="alive"), String, "after")
    probe_b.listen("after", String)
    with ros.running(probe_a, probe_b):
        assert probe_b.wait_for_messages("after", n=3, timeout=10)[0].data == "alive"
