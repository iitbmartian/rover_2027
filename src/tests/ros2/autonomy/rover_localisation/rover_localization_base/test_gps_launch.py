"""gps_fusion.launch.py with a changed base file: a fix without a covariance gets one, the first
passed on is the origin from several, and it becomes odometry/gps."""

import tempfile
import time
import unittest
from pathlib import Path

import launch_testing
import pytest
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_testing.actions import ReadyToTest
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rover_test_utils import Probe
from sensor_msgs.msg import Imu, NavSatFix

SHARE = Path(get_package_share_directory("rover_localization_base"))


# the layer marker has to be here: a module level pytestmark is not seen on a launch test
@pytest.mark.launch_test
@pytest.mark.rostest
def generate_test_description():
    folder = Path(tempfile.mkdtemp())
    config = folder / "base.yaml"
    base = yaml.safe_load((SHARE / "config" / "localization_base.yaml").read_text())
    base["gps"] |= {"horizontal_stddev": 0.5, "variance_floor": 0.01, "origin_fixes": 5}
    config.write_text(yaml.safe_dump(base))
    gps = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(SHARE / "launch" / "gps_fusion.launch.py")),
        launch_arguments={"base_config_file": str(config), "gps_topic": "/my/fix"}.items(),
    )
    return LaunchDescription([gps, ReadyToTest()])


class TestGpsConversion(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.context = rclpy.context.Context()
        rclpy.init(context=cls.context)
        cls.probe = Probe("launch_probe", context=cls.context)
        cls.probe.listen("gps_relay", NavSatFix)
        cls.probe.listen("odometry/gps", Odometry)
        cls.fix = cls.probe.create_publisher(NavSatFix, "/my/fix", 10)
        cls.imu = cls.probe.create_publisher(Imu, "imu_relay", 10)
        cls.odom = cls.probe.create_publisher(Odometry, "odometry/filtered", 10)
        cls.executor = SingleThreadedExecutor(context=cls.context)
        cls.executor.add_node(cls.probe)

    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown()
        cls.probe.destroy_node()
        rclpy.shutdown(context=cls.context)

    def send(self):
        stamp = self.probe.get_clock().now().to_msg()
        fix = NavSatFix(latitude=0.001, longitude=0.002, altitude=1.0)
        fix.header.stamp, fix.header.frame_id = stamp, "base_footprint"
        imu = Imu()
        imu.header.stamp, imu.header.frame_id = stamp, "base_footprint"
        imu.orientation.w = 1.0
        odom = Odometry(child_frame_id="base_footprint")
        odom.header.stamp, odom.header.frame_id = stamp, "odom"
        odom.pose.pose.orientation.w = 1.0
        self.fix.publish(fix)
        self.imu.publish(imu)
        self.odom.publish(odom)
        time.sleep(0.05)

    def test_a_fix_gets_a_covariance_and_becomes_odometry(self):
        deadline = time.monotonic() + 40.0
        while not (self.probe.messages("gps_relay") and self.probe.messages("odometry/gps")):
            self.assertLess(time.monotonic(), deadline, "no gps_relay or odometry/gps")
            self.send()
            self.executor.spin_once(timeout_sec=0.01)
        first = self.probe.messages("gps_relay")[0]
        self.assertAlmostEqual(first.position_covariance[0], 0.26 / 5)  # the mean of 5 fixes
        while len(self.probe.messages("gps_relay")) < 3:
            self.assertLess(time.monotonic(), deadline, "no fix after the origin")
            self.send()
            self.executor.spin_once(timeout_sec=0.01)
        fix = self.probe.messages("gps_relay")[-1]
        diagonal = list(fix.position_covariance)[::4]
        for got, wanted in zip(diagonal, [0.26, 0.26, 0.0116], strict=True):
            self.assertAlmostEqual(got, wanted)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_the_relay_leaves_cleanly(self, proc_info):
        for info in proc_info:
            if info.process_name.startswith("gps_relay"):
                self.assertEqual(info.returncode, 0, info.process_name)
