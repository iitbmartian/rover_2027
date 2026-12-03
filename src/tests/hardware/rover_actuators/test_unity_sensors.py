"""Unity's IMU and ground truth are republished with the ROS time, bad values are dropped."""

import math

import pytest
from nav_msgs.msg import Odometry
from rover_actuators.unity_adapter_node import UnityAdapterNode
from rover_test_utils import Probe, wait_for
from sensor_msgs.msg import Imu

pytestmark = pytest.mark.ros


def imu(wz):
    msg = Imu()
    msg.header.frame_id = "imu_link"
    msg.header.stamp.sec = 12  # Unity's physics time
    msg.angular_velocity.z = wz
    return msg


def test_the_imu_and_truth_get_the_ros_time_and_bad_values_are_dropped(ros):
    probe = Probe("unity_side")
    imu_in = probe.create_publisher(Imu, "unity/imu", 10)
    odom_in = probe.create_publisher(Odometry, "unity/odom", 10)
    probe.listen("imu/data", Imu)
    probe.listen("odom", Odometry)
    node = UnityAdapterNode()
    with ros.running(probe, node):
        wait_for(lambda: imu_in.get_subscription_count() and odom_in.get_subscription_count(), 10)
        wait_for(lambda: probe.count_publishers("imu/data"), 10)

        def arrived():
            imu_in.publish(imu(math.nan))
            imu_in.publish(imu(0.5))
            truth = Odometry()
            truth.pose.pose.position.x = 1.0
            odom_in.publish(truth)
            return probe.messages("imu/data") and probe.messages("odom")

        wait_for(arrived, 10, "the relayed messages")
        for msg in probe.messages("imu/data"):
            assert msg.angular_velocity.z == 0.5 and msg.header.frame_id == "imu_link"
            assert msg.header.stamp.sec > 1_000_000  # the ROS time, not Unity's
        assert probe.messages("odom")[-1].pose.pose.position.x == 1.0
