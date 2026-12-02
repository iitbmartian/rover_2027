"""The node with fake neighbours: what it publishes and reports, and that its file is declared."""

import pytest
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.parameter import Parameter
from rover_histogram_filter.histogram_node import HistogramNode
from rover_histogram_filter.measurements import quaternion_from_rpy
from rover_histogram_filter.settings import DEFAULTS, load, node_parameters
from rover_localization_base.rl_settings import FILTER_SWITCHES, switches
from rover_test_utils import Probe, contract_problems, load_contract, unknown_parameters, wait_for
from sensor_msgs.msg import Imu
from tf2_msgs.msg import TFMessage

pytestmark = pytest.mark.ros

SHARE = get_package_share_directory("rover_histogram_filter")
WHEELS = ("wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr")


def wheel(stamp, vx):
    msg = Odometry()
    msg.header.stamp = stamp
    msg.twist.twist.linear.x = vx
    msg.twist.covariance[0] = msg.twist.covariance[7] = 0.01
    return msg


class Feed:
    """Wheels and the body yaw rate at 50 Hz, on the clock of the probe."""

    def __init__(self, probe, vx=0.5, yaw_rate=0.0, gps=None):
        self.probe, self.vx, self.yaw_rate, self.gps_at = probe, vx, yaw_rate, gps
        probe.listen("odometry/filtered", Odometry)
        probe.listen("tf", TFMessage)
        probe.listen("/diagnostics", DiagnosticArray)
        self.wheels = {w: probe.create_publisher(Odometry, f"{w}/odom_relayed", 10) for w in WHEELS}
        self.body = probe.create_publisher(Odometry, "wheel_odom/body", 10)
        self.gps = probe.create_publisher(Odometry, "odometry/gps", 10)
        probe.create_timer(0.02, self.send)

    def send(self):
        stamp = self.probe.get_clock().now().to_msg()
        for pub in self.wheels.values():
            pub.publish(wheel(stamp, self.vx))
        body = wheel(stamp, self.vx)
        body.twist.twist.angular.z = self.yaw_rate
        body.twist.covariance[35] = 0.01
        self.body.publish(body)
        if self.gps_at is not None:
            fix = Odometry()
            fix.header.stamp = stamp
            fix.pose.pose.position.x, fix.pose.pose.position.y = self.gps_at
            fix.pose.covariance[0] = fix.pose.covariance[7] = 0.01
            self.gps.publish(fix)


def test_the_estimate_follows_the_wheels_and_leaves_as_odometry_and_tf(ros):
    probe, node = Probe(), HistogramNode()
    Feed(probe)
    with ros.running(node, probe):
        wait_for(lambda: len(probe.messages("odometry/filtered")) > 100, 30, "the estimate")
        last = probe.messages("odometry/filtered")[-1]
        frames = {
            (t.header.frame_id, t.child_frame_id)
            for m in probe.messages("tf")
            for t in m.transforms
        }
    assert (last.header.frame_id, last.child_frame_id) == ("odom", "base_footprint")
    assert last.twist.twist.linear.x == pytest.approx(0.5, abs=0.05)
    assert last.pose.pose.position.x > 0.5
    assert ("odom", "base_footprint") in frames
    assert 0.0 < last.pose.covariance[0] < 100.0 and last.pose.covariance[35] > 0.0


def test_without_gps_the_diagnostics_say_dead_reckoning(ros):
    probe, node = Probe(), HistogramNode()
    Feed(probe)
    with ros.running(node, probe):
        wait_for(lambda: probe.messages("/diagnostics"), 30, "diagnostics")
    status = probe.messages("/diagnostics")[-1].status[0]
    values = {kv.key: kv.value for kv in status.values}
    assert status.name == "histogram_filter_node: belief" and "dead reckoning" in status.message
    assert values["dead_reckoning"] == "True" and values["corrections"] == "0"


def test_a_gps_fix_narrows_the_belief_and_ends_dead_reckoning(ros):
    probe = Probe()
    node = HistogramNode(parameter_overrides=[Parameter("use_gps", value=True)])
    Feed(probe, vx=0.0, gps=(1.0, 0.0))
    with ros.running(node, probe):
        wait_for(
            lambda: probe.messages("odometry/filtered")
            and probe.messages("odometry/filtered")[-1].pose.pose.position.x > 0.8,
            30,
            "the estimate to reach the fix",
        )
        wait_for(lambda: probe.messages("/diagnostics"), 30, "diagnostics")
    last = probe.messages("odometry/filtered")[-1]
    assert last.pose.pose.position.x == pytest.approx(1.0, abs=0.15)
    assert last.pose.covariance[0] < 0.05
    values = {kv.key: kv.value for kv in probe.messages("/diagnostics")[-1].status[0].values}
    assert values["dead_reckoning"] == "False"


def test_the_tilt_of_the_imu_reaches_the_output(ros):
    probe = Probe()
    node = HistogramNode(parameter_overrides=[Parameter("use_imu", value=True)])
    Feed(probe)
    imu = probe.create_publisher(Imu, "imu_relay", 10)

    def send():
        msg = Imu()
        msg.header.stamp = probe.get_clock().now().to_msg()
        (
            msg.orientation.x,
            msg.orientation.y,
            msg.orientation.z,
            msg.orientation.w,
        ) = quaternion_from_rpy(0.2, 0.0, 0.0)
        msg.orientation_covariance[0] = msg.orientation_covariance[8] = 0.1
        msg.angular_velocity_covariance[8] = 0.01
        imu.publish(msg)

    probe.create_timer(0.02, send)
    with ros.running(node, probe):
        wait_for(lambda: len(probe.messages("odometry/filtered")) > 100, 30, "the estimate")
        out = probe.messages("odometry/filtered")[-1]
    assert 2.0 * out.pose.pose.orientation.x == pytest.approx(0.2, abs=0.03)


def test_the_belief_is_published_as_a_grid_only_when_asked(ros):
    probe = Probe()
    probe.listen("histogram_filter/belief", OccupancyGrid)
    node = HistogramNode(
        parameter_overrides=[
            Parameter("filter.publish_grid", value=True),
            Parameter("filter.grid_period", value=0.2),
        ]
    )
    with ros.running(node, probe):
        wait_for(lambda: probe.messages("histogram_filter/belief"), 30, "the grid")
    grid = probe.messages("histogram_filter/belief")[-1]
    assert grid.info.width == grid.info.height == len(grid.data) ** 0.5 and max(grid.data) == 100
    quiet = HistogramNode()
    try:
        assert quiet.grid_pub is None
    finally:
        quiet.destroy_node()


def test_the_imu_is_only_listened_to_when_it_is_switched_on(ros):
    quiet = HistogramNode()
    try:
        assert quiet.count_subscribers("imu_relay") == 0
    finally:
        quiet.destroy_node()


def test_every_key_of_the_file_is_declared_by_the_node(ros):
    settings = load(f"{SHARE}/config/localization.yaml")
    node = HistogramNode()
    try:
        for flags in ({}, {"use_imu": "true", "use_gps": "true", "high_rate": "true"}):
            on = switches(settings, FILTER_SWITCHES, flags)
            assert unknown_parameters(node, node_parameters(settings, on)) == []
        assert set(DEFAULTS) <= set(node.get_parameters_by_prefix("").keys())
    finally:
        node.destroy_node()


def test_the_node_matches_the_contract(ros):
    watcher = Probe("contract_watcher")
    node = HistogramNode()
    contract = load_contract(f"{SHARE}/contract.yaml")
    for side in ("subscribes", "publishes"):
        contract[side] = [
            e for e in contract[side] if "from" not in e and "only with" not in e.get("note", "")
        ]
    with ros.running(watcher, node):
        assert contract_problems(watcher, contract, [node.get_name()], timeout=10) == []
