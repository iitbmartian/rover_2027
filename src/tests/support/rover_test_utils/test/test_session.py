import signal
import sys
import time

import pytest
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.task import Future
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


# a launch that exits and leaves a child behind, as `ros2 launch` can leave a Gazebo server
LAUNCHER = (
    "import subprocess, sys, time\n"
    f"child = subprocess.Popen([sys.executable, '-c', {STUBBORN!r}], stdout=subprocess.PIPE)\n"
    "child.stdout.readline()\n"
    "print(child.pid, flush=True)\n"
    "{end}\n"
)


def running(pid):
    try:
        with open(f"/proc/{pid}/stat") as f:
            return f.read().rsplit(")", 1)[1].split()[0] != "Z"
    except FileNotFoundError:
        return False


@pytest.mark.unit
@pytest.mark.parametrize("end", ["sys.exit(0)", "time.sleep(60)"])
def test_stopping_a_process_leaves_none_of_its_children(end):
    with NodeProcess([sys.executable, "-c", LAUNCHER.replace("{end}", end)]) as proc:
        child = int(wait_for(lambda: proc.output().split(), 10, "the child")[0])
        if end == "sys.exit(0)":
            proc.wait_exit()
        proc.stop(signal.SIGINT)
        assert not running(child)


@pytest.mark.unit
def test_leaving_the_with_block_kills_what_outlived_the_process():
    with NodeProcess([sys.executable, "-c", LAUNCHER.replace("{end}", "sys.exit(0)")]) as proc:
        child = int(wait_for(lambda: proc.output().split(), 10, "the child")[0])
        proc.wait_exit()
    assert not running(child)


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


class ForgetfulServer(Node):
    """Never answers its first request, as when a request is lost while the service appears."""

    def __init__(self):
        super().__init__("forgetful_server")
        self.requests = 0
        # a group that lets the second request in while the first one is open
        group = ReentrantCallbackGroup()
        self.create_service(Trigger, "forgetful", self.answer, callback_group=group)

    async def answer(self, request, response):
        self.requests += 1
        if self.requests == 1:
            await Future()
        response.success = True
        return response


@pytest.mark.ros
def test_a_lost_question_is_asked_again_only_when_the_caller_wants_it(ros):
    server, probe = ForgetfulServer(), Probe("asker")
    with ros.running(server, probe):
        with pytest.raises(AssertionError, match="the answer of forgetful"):
            probe.call(Trigger, "forgetful", Trigger.Request(), timeout=1.0)
        assert server.requests == 1
        server.requests = 0
        answer = probe.call(Trigger, "forgetful", Trigger.Request(), timeout=5.0, ask_again=0.3)
        assert answer.success and server.requests == 2
