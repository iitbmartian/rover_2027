import signal
import sys

import pytest
from rosgraph_msgs.msg import Clock
from rover_test_utils import NodeProcess, Probe, assert_clean_exit, wait_for
from rover_test_utils.clock import ClockPublisher
from std_msgs.msg import String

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
def test_assert_clean_exit_rejects_a_traceback():
    assert_clean_exit(0, "all fine")
    with pytest.raises(AssertionError):
        assert_clean_exit(0, "Traceback (most recent call last)")
    with pytest.raises(AssertionError):
        assert_clean_exit(1, "")
