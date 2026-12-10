"""The node with fake neighbours: what it publishes and reports, and that its file is declared."""

import math

import pytest
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from nav_msgs.msg import Odometry
from rover_localization_base.rl_settings import FILTER_SWITCHES, switches
from rover_test_utils import (
    NodeProcess,
    Probe,
    contract_problems,
    declared_parameters,
    load_contract,
    parameters_file,
    program,
    settle,
    wait_for,
)
from rover_ukf_custom.settings import load, node_parameters
from sensor_msgs.msg import Imu
from tf2_msgs.msg import TFMessage

pytestmark = pytest.mark.ros

SHARE = get_package_share_directory("rover_ukf_custom")


def start(*parameters):
    return NodeProcess(program("rover_ukf_custom", "ukf_custom", *parameters))


def quaternion_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


WHEELS = ("wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr")


def wheel(stamp, vx, vy=0.0):
    msg = Odometry()
    msg.header.stamp = stamp
    msg.twist.twist.linear.x = vx
    msg.twist.twist.linear.y = vy
    msg.twist.covariance[0] = msg.twist.covariance[7] = msg.twist.covariance[14] = 0.01
    return msg


class Feed:
    """Wheels and the body yaw rate at 50 Hz, on the clock of the probe."""

    def __init__(self, probe, vx=0.5, yaw_rate=0.0):
        self.probe, self.vx, self.yaw_rate = probe, vx, yaw_rate
        probe.listen("odometry/filtered", Odometry)
        probe.listen("tf", TFMessage)
        probe.listen("/diagnostics", DiagnosticArray)
        self.wheels = {w: probe.create_publisher(Odometry, f"{w}/odom_relayed", 10) for w in WHEELS}
        self.body = probe.create_publisher(Odometry, "mobility/wheel_odom", 10)
        self.imu = probe.create_publisher(Imu, "imu_relay", 10)
        probe.create_timer(0.02, self.send)

    def send(self):
        stamp = self.probe.get_clock().now().to_msg()
        for pub in self.wheels.values():
            pub.publish(wheel(stamp, self.vx))
        body = wheel(stamp, self.vx)
        body.twist.twist.angular.z = self.yaw_rate
        body.twist.covariance[35] = 0.01
        self.body.publish(body)


def test_the_estimate_follows_the_wheels_and_leaves_as_odometry_and_tf(ros):
    probe = Probe()
    Feed(probe, vx=0.5, yaw_rate=0.0)
    with ros.running(probe), start():
        wait_for(lambda: len(probe.messages("odometry/filtered")) > 100, 30, "the estimate")
        last = probe.messages("odometry/filtered")[-1]
        frames = {
            (t.header.frame_id, t.child_frame_id)
            for m in probe.messages("tf")
            for t in m.transforms
        }
    assert (last.header.frame_id, last.child_frame_id) == ("odom", "base_footprint")
    assert last.twist.twist.linear.x == pytest.approx(0.5, abs=0.05)
    assert last.pose.pose.position.x > 0.2
    assert ("odom", "base_footprint") in frames
    assert last.pose.covariance[0] > 0.0 and math.isfinite(last.pose.covariance[0])


def test_the_diagnostics_count_what_the_filter_has_done(ros):
    probe = Probe()
    Feed(probe)
    with ros.running(probe), start():
        wait_for(lambda: probe.messages("/diagnostics"), 30, "diagnostics")
        wait_for(
            lambda: any(
                kv.key == "wheel_fl.updates" and int(kv.value) > 20
                for kv in probe.messages("/diagnostics")[-1].status[0].values
            ),
            30,
            "updates",
        )
    status = probe.messages("/diagnostics")[-1].status[0]
    keys = {kv.key for kv in status.values}
    assert status.name == "ukf_custom_node: filter" and status.level == DiagnosticStatus.OK
    assert {
        "out_of_order",
        "covariance_resets",
        "covariance_repairs",
        "refused_corrections",
    } <= keys


def listeners(ros, *parameters):
    """How many subscribers imu_relay gets from a node started with `parameters`."""
    probe = Probe()
    imu = probe.create_publisher(Imu, "imu_relay", 10)
    with ros.running(probe), start(*parameters):
        wait_for(lambda: "ukf_custom_node" in probe.get_node_names(), 30, "the node")
        settle(1.0)
        return imu.get_subscription_count()


def test_the_imu_is_only_listened_to_when_it_is_switched_on(ros):
    assert listeners(ros) == 0
    assert listeners(ros, "use_imu:=true", "filter.two_d_mode:=false") == 1


def test_every_key_of_the_file_is_declared_by_the_node(ros, tmp_path):
    settings = load(f"{SHARE}/config/localization.yaml")
    for number, flags in enumerate(
        ({}, {"use_imu": "true", "use_gps": "true", "high_rate": "true"})
    ):
        on = switches(settings, FILTER_SWITCHES, flags)
        params = node_parameters(settings, on)
        probe = Probe("declared_probe")
        file = parameters_file(tmp_path / f"{number}.yaml", "ukf_custom_node", params)
        argv = program("rover_ukf_custom", "ukf_custom") + ["--params-file", file]
        with ros.running(probe), NodeProcess(argv) as process:
            try:
                declared = declared_parameters(probe, "ukf_custom_node", timeout=30)
            except AssertionError:
                raise AssertionError(process.output()) from None
        assert sorted(set(params) - declared) == []


def test_the_node_matches_the_contract(ros):
    watcher = Probe("contract_watcher")
    contract = load_contract(f"{SHARE}/contract.yaml")
    for side in ("subscribes", "publishes"):
        contract[side] = [
            e for e in contract[side] if "from" not in e and "only with" not in e.get("note", "")
        ]
    with ros.running(watcher), start():
        wait_for(lambda: "ukf_custom_node" in watcher.get_node_names(), 30, "the node")
        assert contract_problems(watcher, contract, ["ukf_custom_node"], timeout=15) == []


def imu_message(stamp, roll, pitch, orientation=True):
    msg = Imu()
    msg.header.stamp = stamp
    msg.angular_velocity.z = 0.3
    msg.orientation_covariance[0] = 0.1 if orientation else -1.0
    msg.orientation_covariance[4] = 0.1
    msg.angular_velocity_covariance[0] = msg.angular_velocity_covariance[4] = 0.01
    msg.angular_velocity_covariance[8] = 0.01
    x, y, z, w = quaternion_from_rpy(roll, pitch, 0.0)
    msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = x, y, z, w
    return msg


@pytest.mark.parametrize("orientation,roll", [(True, 0.2), (False, 0.0)])
def test_the_imu_gives_the_tilt_when_it_has_an_orientation_and_the_rates_always(
    ros, orientation, roll
):
    probe = Probe()
    feed = Feed(probe, yaw_rate=0.3)
    imu = probe.create_publisher(Imu, "imu_relay", 10)
    probe.create_timer(
        0.02,
        lambda: imu.publish(imu_message(probe.get_clock().now().to_msg(), 0.2, 0.0, orientation)),
    )
    assert feed is not None
    with ros.running(probe), start("use_imu:=true", "filter.two_d_mode:=false"):
        wait_for(lambda: len(probe.messages("odometry/filtered")) > 150, 30, "the estimate")
        out = probe.messages("odometry/filtered")[-1]
    tilt = 2.0 * (out.pose.pose.orientation.x)  # small angles: x of the quaternion is half the roll
    assert tilt == pytest.approx(roll, abs=0.03)
    assert out.twist.twist.angular.z == pytest.approx(0.3, abs=0.05)
