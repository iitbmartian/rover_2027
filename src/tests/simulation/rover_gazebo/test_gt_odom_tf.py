"""gt_odom_tf: the pose it republishes, the poses it drops, and how it leaves."""

import signal
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from rover_gazebo.gt_odom_tf import GtOdomTfNode, transform_from_odom
from rover_test_utils import (
    NodeProcess,
    Probe,
    assert_clean_exit,
    contract_problems,
    load_contract,
    settle,
    wait_for,
)
from tf2_msgs.msg import TFMessage

pytestmark = pytest.mark.ros

SCRIPT = str(Path(get_package_prefix("rover_gazebo")) / "lib" / "rover_gazebo" / "gt_odom_tf.py")


def odometry(x=1.0, w=1.0, field=None, value=0.0):
    msg = Odometry()
    msg.header.stamp.sec = 7
    msg.header.frame_id, msg.child_frame_id = "rover/odom", "rover/base"
    pose = msg.pose.pose
    pose.position.x, pose.position.y, pose.position.z = x, 2.0, 3.0
    pose.orientation.w = w
    if field:
        part, axis = field.split(".")
        setattr(getattr(pose, part), axis, value)
    return msg


def test_the_pose_and_stamp_are_copied_under_the_configured_frames():
    t = transform_from_odom(odometry(), "odom", "base_footprint")
    assert t.header.stamp.sec == 7
    assert (t.header.frame_id, t.child_frame_id) == ("odom", "base_footprint")
    moved = t.transform.translation
    assert (moved.x, moved.y, moved.z) == (1.0, 2.0, 3.0)
    assert t.transform.rotation.w == 1.0


@pytest.mark.parametrize("value", [float("nan"), float("inf"), float("-inf")])
@pytest.mark.parametrize(
    "field",
    [f"position.{a}" for a in "xyz"] + [f"orientation.{a}" for a in "xyzw"],
)
def test_a_pose_that_is_not_finite_gives_no_transform(field, value):
    assert transform_from_odom(odometry(field=field, value=value), "odom", "base") is None


def test_only_good_poses_reach_tf(ros):
    probe, node = Probe("odom_source"), GtOdomTfNode()
    probe.listen("tf", TFMessage, 100)
    pub = probe.create_publisher(Odometry, "odom", 10)
    with ros.running(node, probe):
        wait_for(lambda: pub.get_subscription_count() and node.count_subscribers("tf"), 10, "peers")
        pub.publish(odometry(x=float("nan")))
        pub.publish(odometry(w=float("inf")))
        pub.publish(odometry(x=4.0))
        probe.wait_for_messages("tf")
        settle(0.5)
        sent = [t for m in probe.messages("tf") for t in m.transforms]
    assert [t.transform.translation.x for t in sent] == [4.0]


def test_the_frame_names_cannot_change_while_running(ros):
    node = GtOdomTfNode()
    try:
        result = node.set_parameters([Parameter("odom_frame_id", value="other")])[0]
        assert not result.successful
    finally:
        node.destroy_node()


def test_the_node_matches_the_contract(ros):
    contract = load_contract(Path(get_package_share_directory("rover_gazebo")) / "contract.yaml")
    own = {
        "subscribes": [e for e in contract["subscribes"] if e["topic"] == "odom"],
        "publishes": [e for e in contract["publishes"] if e["topic"] == "tf"],
    }
    watcher, node = Probe("gt_watcher"), GtOdomTfNode()
    with ros.running(watcher, node):
        assert contract_problems(watcher, own, ["gt_odom_tf"], timeout=10) == []


@pytest.mark.parametrize("sim_time", ["false", "true"])
@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM])
def test_the_program_exits_cleanly_on_a_signal(sig, sim_time):
    command = [SCRIPT, "--ros-args", "-p", f"use_sim_time:={sim_time}"]
    with NodeProcess(command) as node:
        wait_for(lambda: "republishing" in node.output(), 30, "the node to start")
        code = node.stop(sig)
    assert_clean_exit(code, node.output())
