"""The four nodes with fake neighbours: what they publish, lost input and bad input."""

import math

import pytest
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from rover_localization_base.covariance_relay_node import CovarianceRelayNode
from rover_localization_base.steer_wheel_relay_node import SteerWheelRelayNode
from rover_localization_base.steer_wheel_splitter_node import SteerWheelSplitterNode
from rover_localization_base.wheel_body_velocity_node import WheelBodyVelocityNode
from rover_msgs.msg import WheelNoiseMode
from rover_test_utils import Probe, settle, wait_for
from sensor_msgs.msg import Imu, JointState

pytestmark = pytest.mark.ros

NAN = float("nan")
JOINTS = [f"{w}_{k}" for w in ("fl", "fr", "bl", "br") for k in ("drive", "steer")]
WHEELS = ("wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr")


def joints(t):
    msg = JointState(name=list(JOINTS))
    msg.header.stamp.sec = int(t)
    msg.header.stamp.nanosec = int(round((t % 1.0) * 1e9))
    msg.position = [float(i) for i in range(1, 9)]
    msg.velocity = [float(10 * i) for i in range(1, 9)]
    return msg


def test_the_splitter_sends_each_wheel_and_survives_a_clock_reset(ros):
    probe, node = Probe(), SteerWheelSplitterNode()
    for wheel in WHEELS:
        probe.listen(f"{wheel}/steer_encoder", JointState)
    pub = probe.create_publisher(JointState, "mobility/joint_states", 10)
    with ros.running(node, probe):
        wait_for(lambda: pub.get_subscription_count(), 10, "the splitter")
        wait_for(
            lambda: node.pubs["wheel_rr"].get_subscription_count()
            and node.pubs["wheel_fl"].get_subscription_count(),
            10,
            "the listener",
        )
        pub.publish(joints(100.0))
        first = probe.wait_for_messages("wheel_rr/steer_encoder")[0]
        pub.publish(joints(0.5))
        probe.wait_for_messages("wheel_rr/steer_encoder", 2)
    assert first.header.frame_id == "base_footprint" and first.header.stamp.sec == 100
    assert list(first.name) == ["drive", "steer"]
    assert list(first.position) == [7.0, 8.0]
    assert list(first.velocity) == [70.0, 80.0]


def encoder(drive, steer):
    msg = JointState(name=["drive", "steer"], position=[0.0, steer], velocity=[drive, 0.0])
    msg.header.stamp.sec = 5
    return msg


class Relay:
    def __init__(self, probe, node):
        self.probe, self.node = probe, node
        probe.listen("wheel_fl/odom_relayed", Odometry)
        self.encoder = probe.create_publisher(JointState, "wheel_fl/steer_encoder", 10)
        self.mode = probe.create_publisher(WheelNoiseMode, "wheel_fl/noise_mode", 10)

    def wait(self):
        wait_for(
            lambda: self.encoder.get_subscription_count()
            and self.mode.get_subscription_count()
            and self.node.pub.get_subscription_count(),
            10,
            "the relay",
        )

    def reading(self, drive=2.0, steer=0.0):
        count = self.probe.count("wheel_fl/odom_relayed")
        self.encoder.publish(encoder(drive, steer))
        return self.probe.wait_for_messages("wheel_fl/odom_relayed", count + 1)[-1]

    def set_mode(self, on, mean, stddev, expected):
        self.mode.publish(WheelNoiseMode(noisy_mode=on, mean=mean, stddev=stddev))
        wait_for(lambda: self.node.model.noise_mode == expected, 10, f"noise mode {expected}")


def test_the_relay_projects_the_wheel_speed_and_ignores_bad_noise_requests(ros):
    probe, node = Probe(), SteerWheelRelayNode()
    relay = Relay(probe, node)
    with ros.running(node, probe):
        relay.wait()
        clean = relay.reading(2.0, math.pi / 2)
        assert (clean.header.frame_id, clean.child_frame_id) == ("odom", "base_footprint")
        assert clean.header.stamp.sec == 5
        assert clean.twist.twist.linear.x == pytest.approx(0.0, abs=1e-9)
        assert clean.twist.twist.linear.y == pytest.approx(2.0 * 0.14985)
        assert clean.twist.covariance[0] == pytest.approx(0.01)

        for mean, stddev in ((NAN, 0.1), (0.0, NAN), (0.0, -0.5)):
            relay.mode.publish(WheelNoiseMode(noisy_mode=True, mean=mean, stddev=stddev))
            settle(0.2)
            assert relay.reading().twist.twist.linear.x == pytest.approx(2.0 * 0.14985)

        relay.set_mode(True, 0.5, 0.0, (0.5, 0.0))
        assert relay.reading().twist.twist.linear.x == pytest.approx(0.5)
        relay.set_mode(False, 0.0, 0.0, None)
        assert relay.reading().twist.twist.linear.x == pytest.approx(2.0 * 0.14985)


def test_lost_wheel_data_stops_the_body_velocity_and_is_reported(ros):
    probe, node = Probe(), WheelBodyVelocityNode()
    probe.listen("wheel_odom/body", Odometry)
    probe.listen("/diagnostics", DiagnosticArray)
    pubs = {w: probe.create_publisher(Odometry, f"{w}/odom_relayed", 10) for w in WHEELS}
    sending, bad, frozen = set(), set(), set()

    def send():
        for wheel in sorted(sending):
            msg = Odometry()
            if wheel not in frozen:
                msg.header.stamp = probe.get_clock().now().to_msg()
            msg.twist.twist.linear.x = float("nan") if wheel in bad else 0.8
            msg.twist.covariance[0] = msg.twist.covariance[7] = 0.01
            pubs[wheel].publish(msg)

    probe.create_timer(0.01, send)

    def status():
        rows = probe.messages("/diagnostics")
        return rows[-1].status[0] if rows else DiagnosticStatus()

    def says(level, text):
        got = status()
        return got.name == "wheel_body_velocity: wheel data" and (got.level, got.message) == (
            level,
            text,
        )

    def quiet_after_loss():
        settle(0.4)
        count = probe.count("wheel_odom/body")
        settle(0.6)
        return probe.count("wheel_odom/body") == count

    with ros.running(node, probe):
        everything = "no wheel data from wheel_fl, wheel_fr, wheel_rl, wheel_rr"
        wait_for(lambda: says(DiagnosticStatus.ERROR, everything), 10, "no data yet")
        sending.update(WHEELS)
        body = probe.wait_for_messages("wheel_odom/body", 20)[-1]
        assert body.twist.twist.linear.x == pytest.approx(0.8)
        assert (body.header.frame_id, body.child_frame_id) == ("odom", "base_footprint")
        wait_for(lambda: says(DiagnosticStatus.OK, "all four wheels"), 10, "OK")

        sending.discard("wheel_rr")
        wait_for(lambda: says(DiagnosticStatus.ERROR, "no wheel data from wheel_rr"), 10, "one")
        assert quiet_after_loss()

        sending.clear()
        wait_for(lambda: says(DiagnosticStatus.ERROR, everything), 10, "all lost")
        assert quiet_after_loss()

        sending.update(WHEELS)
        count = probe.count("wheel_odom/body")
        probe.wait_for_messages("wheel_odom/body", count + 5)
        wait_for(lambda: says(DiagnosticStatus.OK, "all four wheels"), 10, "OK again")

        # messages keep arriving from all four wheels, but nothing usable comes out
        bad.add("wheel_fl")
        unusable = "no body velocity: wheel stamps apart, values not finite, or clock stopped"
        wait_for(lambda: says(DiagnosticStatus.ERROR, unusable), 10, "a NaN wheel")
        assert quiet_after_loss()
        bad.clear()
        wait_for(lambda: says(DiagnosticStatus.OK, "all four wheels"), 10, "recovered")
        frozen.add("wheel_rr")
        wait_for(lambda: says(DiagnosticStatus.ERROR, unusable), 10, "a frozen stamp")


def test_a_stopped_clock_is_still_reported(ros):
    sim_time = [Parameter("use_sim_time", value=True)]
    probe, node = Probe(), WheelBodyVelocityNode(parameter_overrides=sim_time)
    probe.listen("/diagnostics", DiagnosticArray)
    with ros.running(node, probe):
        rows = probe.wait_for_messages("/diagnostics", 2, timeout=10)
    assert rows[-1].status[0].level == DiagnosticStatus.ERROR


@pytest.mark.parametrize(
    "given,wanted",
    [
        ([-1.0] + [0.0] * 8, [-1.0] + [0.0] * 8),
        ([7.0] * 9, [0.1, 0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.05]),
    ],
)
def test_the_imu_is_passed_on_with_the_filters_covariances(ros, given, wanted):
    probe, node = Probe(), CovarianceRelayNode()
    probe.listen("imu_relay", Imu)
    pub = probe.create_publisher(Imu, "imu/data", 10)
    with ros.running(node, probe):
        wait_for(
            lambda: pub.get_subscription_count() and node.pub.get_subscription_count(),
            10,
            "the relay",
        )
        msg = Imu(orientation_covariance=given)
        msg.angular_velocity.z = 0.2
        pub.publish(msg)
        out = probe.wait_for_messages("imu_relay")[0]
    assert list(out.orientation_covariance) == wanted
    assert list(out.angular_velocity_covariance)[::4] == [0.01] * 3
    assert list(out.linear_acceleration_covariance)[::4] == [0.01] * 3
    assert out.angular_velocity.z == 0.2
