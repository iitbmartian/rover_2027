"""The nodes as programs with fake neighbours: what they publish, lost input and bad input."""

import math

import pytest
from nav_msgs.msg import Odometry
from rover_msgs.msg import WheelNoiseMode
from rover_test_utils import NodeProcess, Probe, program, settle, wait_for
from sensor_msgs.msg import Imu, JointState

pytestmark = pytest.mark.ros

NAN = float("nan")
JOINTS = [f"{w}_{k}" for w in ("fl", "fr", "bl", "br") for k in ("drive", "steer")]
WHEELS = ("wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr")
PACKAGE = "rover_localization_base"


def node(executable, *parameters):
    return NodeProcess(program(PACKAGE, executable, *parameters))


def joints(t):
    msg = JointState(name=list(JOINTS))
    msg.header.stamp.sec = int(t)
    msg.header.stamp.nanosec = int(round((t % 1.0) * 1e9))
    msg.position = [float(i) for i in range(1, 9)]
    msg.velocity = [float(10 * i) for i in range(1, 9)]
    return msg


def test_the_splitter_sends_each_wheel_and_survives_a_clock_reset(ros):
    probe = Probe()
    for wheel in WHEELS:
        probe.listen(f"{wheel}/steer_encoder", JointState)
    pub = probe.create_publisher(JointState, "mobility/joint_states", 10)
    with ros.running(probe), node("steer_wheel_splitter"):
        wait_for(lambda: pub.get_subscription_count(), 30, "the splitter")
        count = [0]

        def sent():
            count[0] += 1
            pub.publish(joints(100.0 + count[0]))
            settle(0.05)
            return probe.count("wheel_rr/steer_encoder") > 0

        wait_for(sent, 30, "a stream")
        first = probe.messages("wheel_rr/steer_encoder")[0]
        pub.publish(joints(0.5))
        before = probe.count("wheel_rr/steer_encoder")
        wait_for(lambda: probe.count("wheel_rr/steer_encoder") > before, 10, "after the reset")
    assert first.header.frame_id == "base_footprint" and first.header.stamp.sec >= 100
    assert list(first.name) == ["drive", "steer"]
    assert list(first.position) == [7.0, 8.0]
    assert list(first.velocity) == [70.0, 80.0]


def encoder(drive, steer):
    msg = JointState(name=["drive", "steer"], position=[0.0, steer], velocity=[drive, 0.0])
    msg.header.stamp.sec = 5
    return msg


class Relay:
    def __init__(self, probe):
        self.probe = probe
        probe.listen("wheel_fl/odom_relayed", Odometry)
        self.encoder = probe.create_publisher(JointState, "wheel_fl/steer_encoder", 10)
        self.mode = probe.create_publisher(WheelNoiseMode, "wheel_fl/noise_mode", 10)

    def wait(self):
        wait_for(
            lambda: self.encoder.get_subscription_count() and self.mode.get_subscription_count(),
            30,
            "the relay",
        )
        settle(0.5)

    def reading(self, drive=2.0, steer=0.0):
        count = self.probe.count("wheel_fl/odom_relayed")
        self.encoder.publish(encoder(drive, steer))
        return self.probe.wait_for_messages("wheel_fl/odom_relayed", count + 1)[-1]

    def set_mode(self, on, mean, stddev, wanted_speed):
        self.mode.publish(WheelNoiseMode(noisy_mode=on, mean=mean, stddev=stddev))
        wait_for(
            lambda: self.reading().twist.twist.linear.x == pytest.approx(wanted_speed),
            10,
            f"noise mode {on}",
        )


def test_the_relay_projects_the_wheel_speed_and_ignores_bad_noise_requests(ros):
    probe = Probe()
    relay = Relay(probe)
    with ros.running(probe), node("steer_wheel_relay"):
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

        relay.set_mode(True, 0.5, 0.0, 0.5)
        relay.set_mode(False, 0.0, 0.0, 2.0 * 0.14985)


def test_test_noise_comes_from_the_parameters_only_when_set(ros):
    probe = Probe()
    relay = Relay(probe)
    with ros.running(probe), node("steer_wheel_relay", "noise_stddev:=2.0", "wheel:=wheel_fl"):
        relay.wait()
        speeds = [relay.reading(0.0).twist.twist.linear.x for _ in range(40)]
    assert max(speeds) - min(speeds) > 0.1  # 2 rad/s of noise on a 0.15 m wheel


@pytest.mark.parametrize(
    "given,wanted",
    [
        ([-1.0] + [0.0] * 8, [-1.0] + [0.0] * 8),
        ([7.0] * 9, [0.1, 0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.05]),
    ],
)
def test_the_imu_is_passed_on_with_the_filters_covariances(ros, given, wanted):
    probe = Probe()
    probe.listen("imu_relay", Imu)
    pub = probe.create_publisher(Imu, "imu/data", 10)
    with ros.running(probe), node("covariance_relay"):
        wait_for(lambda: pub.get_subscription_count(), 30, "the relay")
        settle(0.5)
        msg = Imu(orientation_covariance=given)
        msg.angular_velocity.z = 0.2
        pub.publish(msg)
        out = probe.wait_for_messages("imu_relay")[0]
    assert list(out.orientation_covariance) == wanted
    assert list(out.angular_velocity_covariance)[::4] == [0.01] * 3
    assert list(out.linear_acceleration_covariance)[::4] == [0.01] * 3
    assert out.angular_velocity.z == 0.2
