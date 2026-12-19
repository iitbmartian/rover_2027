"""The nodes of the simulator and the quick comparison: what they record, publish and wait for."""

import math
from types import SimpleNamespace

import pytest
import rclpy
from localisation_testing import compare, sim_compare
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu

pytestmark = pytest.mark.ros


class Sent:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)

    def sendTransform(self, msg):
        self.messages.append(msg)


@pytest.fixture(autouse=True)
def context():
    rclpy.init()
    yield
    rclpy.try_shutdown()


@pytest.fixture
def make():
    nodes = []

    def build(kind, *args, **kwargs):
        nodes.append(kind(*args, **kwargs))
        return nodes[-1]

    yield build
    for node in nodes:
        node.destroy_node()


@pytest.fixture
def node(make, monkeypatch):
    monkeypatch.setattr(sim_compare.rclpy, "spin_once", lambda *_, **__: None)
    return make(sim_compare.Comparison, "empty_world", ["ekf"])


def odometry(sec, x, y, vx=0.0, vy=0.0):
    msg = Odometry()
    msg.header.stamp.sec = sec
    msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
    msg.pose.pose.orientation.w = 1.0
    msg.twist.twist.linear.x, msg.twist.twist.linear.y = vx, vy
    return msg


def test_truth_and_estimates_are_recorded_with_their_stamps(node):
    node.on_truth(odometry(4, 1.0, 2.0, 3.0, 4.0))
    node.on_estimate("ekf", odometry(5, 6.0, 7.0, 0.0, 2.0))
    assert node.truth == [(4.0, 1.0, 2.0, 0.0)] and node.truth_speed == [(4.0, 5.0)]
    assert node.rows["ekf"] == [(5.0, 6.0, 7.0, 0.0)] and node.speeds["ekf"] == [(5.0, 2.0)]


def test_without_a_clock_the_truth_is_stamped_when_it_arrives(make, monkeypatch):
    node = make(sim_compare.Comparison, "mars_1", ["ekf"], sim_time=False)
    monkeypatch.setattr(node, "seconds", lambda: 99.0)
    node.on_truth(odometry(4, 1.0, 2.0, 3.0, 4.0))
    assert node.truth == [(99.0, 1.0, 2.0, 0.0)] and node.truth_speed == [(99.0, 5.0)]


def test_joint_messages_are_counted(node):
    node.on_joints(None)
    node.on_joints(None)
    assert node.joint_messages == 2


def test_with_gps_the_start_pose_is_the_origin(make):
    node = make(sim_compare.Comparison, "empty_world", ["ekf"], gps=True)
    node.start_pub = Sent()
    node.send_start()
    sent = node.start_pub.messages[0]
    assert (sent.header.frame_id, sent.child_frame_id) == ("odom", "base_footprint")
    assert sent.pose.pose.orientation.w == 1.0


def test_with_gps_the_heading_is_sent_relative_to_the_first_one(make):
    node = make(sim_compare.Comparison, "empty_world", ["ekf"], gps=True)
    node.tf = Sent()
    for yaw in (0.4, 0.4 + math.pi / 2):
        msg = Imu()
        msg.orientation.z, msg.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        node.send_heading(msg)
    first, second = node.tf.messages
    assert first.transform.rotation.z == pytest.approx(0.0)
    assert second.transform.rotation.z == pytest.approx(math.sin(math.pi / 4))


def test_a_simulator_that_already_runs_stops_the_run(node, monkeypatch):
    clock = iter([0.0, 1.0, 10.0])
    monkeypatch.setattr(sim_compare, "time", SimpleNamespace(monotonic=lambda: next(clock)))
    monkeypatch.setattr(node, "get_node_names", lambda: ["controller_manager", "other"])
    with pytest.raises(RuntimeError, match="controller_manager already running"):
        node.require_quiet()


def test_a_quiet_domain_lets_the_run_start(node, monkeypatch):
    monkeypatch.setattr(sim_compare, "QUIET", 0.0)
    monkeypatch.setattr(node, "get_node_names", lambda: ["other"])
    node.require_quiet()


def test_waiting_ends_when_a_process_has_died(node):
    dead = SimpleNamespace(poll=lambda: 1, args=["gz", "sim"])
    with pytest.raises(RuntimeError, match="ended while waiting for the truth"):
        node.spin_until(lambda: False, "the truth", 10, [dead])


def test_waiting_ends_after_the_timeout(node):
    alive = SimpleNamespace(poll=lambda: None)
    with pytest.raises(RuntimeError, match="timed out after -1 s waiting for the truth"):
        node.spin_until(lambda: False, "the truth", -1, [alive])


def test_waiting_calls_each_until_the_condition_holds(node):
    calls = []
    node.spin_until(lambda: len(calls) >= 3, "three", 10, [], lambda: calls.append(1))
    assert len(calls) == 3


def test_the_run_waits_until_every_controller_is_active(node):
    active = [SimpleNamespace(name=n, state="active") for n in sim_compare.ACTIVE]
    answer = SimpleNamespace(controller=active)
    asked = []

    def call(request):
        asked.append(request)
        return SimpleNamespace(done=lambda: True, result=lambda: answer)

    node.controllers = SimpleNamespace(service_is_ready=lambda: True, call_async=call)
    node.truth.append((0.0, 0.0, 0.0, 0.0))
    node.wait_for_controllers(SimpleNamespace(poll=lambda: None))
    assert len(asked) == 1


def test_unity_is_waited_for_until_it_gives_everything(node, monkeypatch, capsys):
    def arrive(*_, **__):
        node.joint_messages = 1
        node.truth.append((0.0, 0.0, 0.0, 0.0))
        node.gyro.append(0.0)
        node.fixes.append((1.0, 1.0, 1.0))

    monkeypatch.setattr(sim_compare.rclpy, "spin_once", arrive)
    node.wait_for_unity(SimpleNamespace(poll=lambda: None), gps=True)
    assert "waiting for Unity" in capsys.readouterr().out
    assert node.fixes


def test_waiting_in_simulated_time_follows_the_node_clock(node, monkeypatch):
    times = iter([10.0, 11.0, 12.0, 15.0])
    monkeypatch.setattr(node, "seconds", lambda: next(times))
    node.wait_sim(5.0, [])
    assert next(times, None) is None


def test_the_drive_sends_the_mode_once_and_the_speeds_of_its_segment(node, monkeypatch, capsys):
    segments = iter([("ackermann", 0.5, 0.0, 0.1), None, ("crab", 0.0, 0.3, 0.0)])
    monkeypatch.setattr(sim_compare, "segment_at", lambda *_: next(segments))
    monkeypatch.setattr(sim_compare, "drive_time", lambda _: 10.0)
    now = {"t": 100.0}
    monkeypatch.setattr(node, "seconds", lambda: now["t"])
    node.cmd, node.mode = Sent(), Sent()
    samples = []
    node.usage = {"ekf": SimpleNamespace(sample=lambda: samples.append(1))}

    def steps(seconds, alive, each):
        assert seconds == 10.0
        for t in (101.0, 105.0, 109.0):
            now["t"] = t
            each()

    monkeypatch.setattr(node, "wait_sim", steps)
    assert node.drive([]) == 100.0
    assert [m.data for m in node.mode.messages] == ["ackermann", "crab"]
    assert [(m.twist.linear.x, m.twist.linear.y, m.twist.angular.z) for m in node.cmd.messages] == [
        (0.5, 0.0, 0.1),
        (0.0, 0.3, 0.0),
    ]
    assert samples
    assert "driving 90 %" in capsys.readouterr().out


@pytest.fixture
def driver(make, monkeypatch):
    built = make(compare.Driver, "clean", ["ekf"])
    built.joints, built.wheel_odom = Sent(), Sent()
    built.started = 0.0
    clock = {"wall": 0.0, "ros": 0.0}
    monkeypatch.setattr(compare, "time", SimpleNamespace(monotonic=lambda: clock["wall"]))
    monkeypatch.setattr(built, "seconds", lambda: clock["ros"])
    built.clock = clock
    return built


def test_the_quick_driver_stands_still_first(driver):
    driver.clock.update(wall=2.0, ros=2.0)
    driver.usage = {"ekf": SimpleNamespace(sample=lambda: None)}
    driver.send()
    assert list(driver.joints.messages[0].velocity) == [0.0] * 8
    assert driver.track == [(2.0, 0.0, 0.0, 0.0)] and driver.track_speed == [(2.0, 0.0)]


def test_the_quick_driver_then_drives_and_publishes_both_inputs(driver, monkeypatch):
    monkeypatch.setattr(compare, "steer_at", lambda _: 0.0)
    driver.clock.update(wall=compare.STANDING + 1.0, ros=7.0)
    driver.send()
    driver.clock.update(wall=compare.STANDING + 2.0, ros=8.0)
    driver.send()
    assert driver.begin == 7.0
    assert driver.track_speed[-1] == (8.0, compare.SPEED)
    assert driver.track[-1][1] == pytest.approx(compare.SPEED)
    assert driver.wheel_odom.messages[-1].twist.twist.linear.x == pytest.approx(
        compare.SPEED / driver.scale
    )
    assert not driver.done


def test_the_quick_driver_is_done_when_the_drive_is_over(driver, monkeypatch):
    monkeypatch.setattr(compare, "steer_at", lambda _: None)
    driver.clock.update(wall=compare.STANDING + 1.0)
    driver.send()
    assert driver.done and driver.joints.messages == []


def test_the_quick_driver_stamps_estimates_with_its_own_clock(driver):
    driver.clock["ros"] = 3.5
    driver.on_estimate("ekf", odometry(9, 1.0, 2.0, 0.0, 0.5))
    assert driver.rows["ekf"] == [(3.5, 1.0, 2.0, 0.0)] and driver.speeds["ekf"] == [(3.5, 0.5)]


def test_the_quick_driver_reads_the_ros_clock(make):
    assert make(compare.Driver, "clean", []).seconds() > 0
