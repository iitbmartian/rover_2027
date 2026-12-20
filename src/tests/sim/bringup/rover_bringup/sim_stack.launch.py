#!/usr/bin/env python3
"""The simulated rover as the simulator tests run it, without a window.

ros2 launch sim_stack.launch.py world:=flat.sdf
ros2 launch sim_stack.launch.py autonomy:=true database_path:=/tmp/slam.db

It starts what a person types, each in the order of the README of rover_bringup: sim.launch.py,
the brake (rover_teleop teleop.launch.py input:=none), mobility.launch.py parameters:=gazebo and
with autonomy:=true the filter, SLAM and navigation. The estimators start 8 s after the simulator,
so Gazebo can load the world and bridge first, and Nav2 starts 15 s after it, once /map and the
transforms exist for its costmaps.

Exactly one node owns each transform in map -> odom -> base_footprint: RTAB-Map the first, the
EKF the second. Navigation sends cmd_vel_nav and the drive stack's twist_mux passes it on.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rover_configs import ConfigFiles

ESTIMATORS_DELAY = 8.0  # s, state estimation, SLAM and the depth cloud
NAV2_DELAY = 15.0  # s, navigation, once the map and the transforms exist
GAZEBO_PARAMETERS = "mobility/parameters/gazebo.yaml"  # below configs/
ARGUMENTS = [  # name, default, description
    ("world", "empty_world.sdf", "file in rover_gazebo/worlds/"),
    ("autonomy", "false", "also the filter, SLAM and navigation"),
    ("viz", "false", "rtabmap_viz, with autonomy"),
    ("database_path", "~/.ros/rover_slam.db", "RTAB-Map database, with autonomy"),
]


def included(package, launch_file, **given):
    """Include a launch file in a scoped group with these arguments.

    The group is scoped: an include does not scope launch arguments by itself, so Nav2's
    sim:=true would overwrite the sim:=gazebo of the simulator.
    """
    share = get_package_share_directory(package)
    source = PythonLaunchDescriptionSource(os.path.join(share, "launch", launch_file))
    include = IncludeLaunchDescription(source, launch_arguments=given.items())
    return GroupAction(scoped=True, actions=[include])


class SimStackLaunch:
    """The launch description of the simulated rover for the tests."""

    def description(self):
        """The arguments, the simulator with the drive stack, then the autonomy parts."""
        arguments = [
            DeclareLaunchArgument(name, default_value=default, description=text)
            for name, default, text in ARGUMENTS
        ]
        return LaunchDescription([*arguments, *self.drive(), *self.autonomy()])

    @staticmethod
    def drive():
        """The simulator, the brake and the drive stack."""
        gazebo = str(ConfigFiles().path(GAZEBO_PARAMETERS))
        sim = included(
            "rover_bringup",
            "sim.launch.py",
            sim="gazebo",
            world=LaunchConfiguration("world"),
            gui="false",
            names="",
        )
        # the brake runs with the drive stack, whoever drives; no operator input starts
        brake = included(
            "rover_teleop",
            "teleop.launch.py",
            input="none",
            brake="true",
            params=gazebo,
            names="",
            use_sim_time="false",
        )
        mobility = included(
            "rover_bringup",
            "mobility.launch.py",
            parameters="gazebo",
            names="",
            use_sim_time="auto",
        )
        return [sim, brake, mobility]

    def autonomy(self):
        """Nothing, or with autonomy:=true the parts below."""
        return [OpaqueFunction(function=self._autonomy)]

    def _autonomy(self, context):
        """The filter, SLAM and the depth cloud on a timer, navigation on a later one.

        The arguments are read now: a timer runs its actions after the scope of this file's
        launch configurations is gone.
        """
        if LaunchConfiguration("autonomy").perform(context).lower() not in ("true", "1"):
            return []
        database = LaunchConfiguration("database_path").perform(context)
        viz = LaunchConfiguration("viz").perform(context)
        return [
            TimerAction(
                period=ESTIMATORS_DELAY,
                actions=[self._ekf(), self._slam(database, viz), self._depth_cloud()],
            ),
            TimerAction(period=NAV2_DELAY, actions=[self._navigation(), self._steer_mode()]),
        ]

    @staticmethod
    def _ekf():
        return included(
            "rover_ekf",
            "ekf.launch.py",
            use_imu="true",
            use_gps="false",
            noisy_wheels="false",
            publish_tf="true",
            use_sim_time="true",
        )

    @staticmethod
    def _slam(database, viz):
        return included(
            "rover_slam",
            "slam.launch.py",
            odom_source="ekf",
            localization="false",
            database_path=database,
            delete_db_on_start="true",
            viz=viz,
            rviz="false",
            dense_map="false",
            use_sim_time="true",
        )

    @staticmethod
    def _depth_cloud():
        """Near field obstacle cloud for the local costmap, from the depth image.

        Gazebo stamps its own point cloud with a frame whose axes it does not use, which draws a
        wall beside the rover.
        """
        share = get_package_share_directory("rover_nav2")
        return Node(
            package="rtabmap_util",
            executable="point_cloud_xyz",
            name="depth_cloud",
            output="screen",
            parameters=[os.path.join(share, "config", "depth_cloud.yaml"), {"use_sim_time": True}],
            remappings=[
                ("depth/image", "/camera/depth_image"),
                ("depth/camera_info", "/camera/camera_info"),
                ("cloud", "/camera/depth_points"),
            ],
        )

    @staticmethod
    def _navigation():
        return included(
            "rover_nav2",
            "navigation.launch.py",
            sim="true",
            use_sim_time="true",
            cmd_vel_topic="cmd_vel_nav",  # an input of twist_mux
            # navigation keeps to the simulator's top speeds, like the drive stack and the teleop
            limits_override=str(ConfigFiles().path(GAZEBO_PARAMETERS)),
        )

    @staticmethod
    def _steer_mode():
        """Nav2 asks for a body motion. In an explicit steering mode the same command would sweep
        the wheels instead, so the mode is set when navigation starts."""
        return ExecuteProcess(
            cmd=[
                "ros2",
                "service",
                "call",  # waits until swerve_kinematics serves it
                "mobility/set_steer_mode",
                "rover_msgs/srv/SetSteerMode",
                "{mode: ackermann}",
            ],
            output="screen",
        )


def generate_launch_description():
    """Entry point of ros2 launch."""
    return SimStackLaunch().description()
