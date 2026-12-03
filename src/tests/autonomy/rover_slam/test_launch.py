# Starts slam.launch.py without any sensor and checks the topics of contract.yaml.
import os
import tempfile
import unittest

import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rover_test_utils import contract_problems, isolate_domain, load_contract

isolate_domain()

SHARE = get_package_share_directory("rover_slam")


@pytest.mark.rostest
def generate_test_description():
    scratch = tempfile.mkdtemp()
    # lidar and dense_map together publish every topic of the contract
    arguments = {
        "odom_source": "lidar",
        "dense_map": "true",
        "viz": "false",
        "database_path": os.path.join(scratch, "slam.db"),
    }
    include = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(SHARE, "launch", "slam.launch.py")),
        launch_arguments=arguments.items(),
    )
    return launch.LaunchDescription(
        [
            launch.actions.SetEnvironmentVariable("ROS_LOG_DIR", scratch),
            include,
            launch_testing.actions.ReadyToTest(),
        ]
    ), {"database": arguments["database_path"]}


class TestGraph(unittest.TestCase):
    def test_the_topics_match_the_contract(self, proc_output, database):
        # stopping rtabmap while it is still starting aborts it, so wait until it is up
        proc_output.assertWaitFor("subscribed to", process="rtabmap-", timeout=60, stream="stderr")
        context = rclpy.Context()
        rclpy.init(context=context)
        watcher = rclpy.create_node("contract_watcher", context=context)
        try:
            options = ("dense_map: true", "odom_source: visual or lidar")
            contract = load_contract(os.path.join(SHARE, "contract.yaml"), on=options)
            self.assertEqual(contract_problems(watcher, contract, timeout=30), [])
            self.assertTrue(os.path.exists(database), "the mapper did not open its database")
        finally:
            watcher.destroy_node()
            rclpy.shutdown(context=context)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_the_mapper_and_the_odometry_exit_cleanly(self, proc_info):
        for name in ("rgbd_sync", "icp_odometry", "rtabmap-"):
            launch_testing.asserts.assertExitCodes(proc_info, process=name)
