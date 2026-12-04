"""gps_fusion.launch.py: a fix without a covariance gets one and becomes odometry/gps."""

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
NAVSAT = {
    "imu_topic": "imu_relay",
    "frequency": 30.0,
    "zero_altitude": True,
    "magnetic_declination_radians": 0.0,
    "yaw_offset": 0.0,
    "use_odometry_yaw": False,
    "wait_for_datum": False,
}
SWITCHES = {
    "use_imu": False,
    "use_gps": True,
    "publish_tf": False,
    "wheel_chain": False,
    "high_rate": False,
    "use_sim_time": False,
    "gps_topic": "/gps/fix",
}


# the layer marker has to be here: a module level pytestmark is not seen on a launch test
@pytest.mark.launch_test
@pytest.mark.rostest
def generate_test_description():
    folder = Path(tempfile.mkdtemp())
    config = folder / "filter.yaml"
    config.write_text(yaml.safe_dump({"switches": SWITCHES, "navsat": NAVSAT}))
    gps = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(SHARE / "launch" / "gps_fusion.launch.py")),
        launch_arguments={"config_file": str(config), "gps_topic": "/my/fix"}.items(),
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
        fix = self.probe.messages("gps_relay")[-1]
        self.assertEqual(list(fix.position_covariance)[::4], [0.25, 0.25, 1.0])
        odometry = self.probe.messages("odometry/gps")[-1]
        self.assertAlmostEqual(odometry.pose.covariance[0], 0.25, delta=0.01)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_the_relay_leaves_cleanly(self, proc_info):
        for info in proc_info:
            if info.process_name.startswith("gps_relay"):
                self.assertEqual(info.returncode, 0, info.process_name)
