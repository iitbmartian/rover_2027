"""Start Gazebo with the rover's world, put the rover in and start its controllers.

ros2 launch rover_gazebo gazebo.launch.py world:=flat.sdf gui:=false

It starts gz sim, the bridge and the spawn of the model, then the controllers one after another.
The model itself is not made here: the spawn reads it from the robot_description topic, which
robot_state_publisher of rover_bringup joints.launch.py domain:=gazebo publishes with the xacro
arguments of rover_gazebo.launching.gazebo_model. The drive adapter comes from adapter.launch.py,
the drive stack and the brake are the person's to start, as the README of rover_bringup lists.

The order, each step once the one before it exists: spawn, joint_state_broadcaster, the suspension
coupling, the suspension holds, the drive controllers.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

PACKAGE = "rover_gazebo"
ARGUMENTS = [  # name, default, description
    (
        "world",
        "empty_world.sdf",
        "file in rover_gazebo/worlds/: empty_world.sdf, flat.sdf, ledge.sdf, bars.sdf, "
        "marsyard.sdf",
    ),
    (
        "physics_engine",
        "",
        "gz sim --physics-engine value, e.g. gz-physics-bullet-featherstone-plugin; "
        "empty keeps gz sim's own default (DART)",
    ),
    ("gui", "true", "false runs the server alone, which is what the test harness wants"),
    ("x", "0.0", "spawn position, m"),
    ("y", "0.0", "spawn position, m"),
    ("z", "0.02", "spawn position, m"),
    ("yaw", "0.0", "spawn heading, rad"),
]


class GazeboLaunch:
    """The launch description of the simulator and its controllers."""

    def description(self):
        """The arguments, then the simulator, the bridge, the spawn and the controller chain."""
        arguments = [
            DeclareLaunchArgument(name, default_value=default, description=text)
            for name, default, text in ARGUMENTS
        ]
        spawn = self._spawn()
        return LaunchDescription(
            [*arguments, self._gz(), self._bridge(), spawn, *self._chain(spawn)]
        )

    @staticmethod
    def _gz():
        world = PathJoinSubstitution(
            [FindPackageShare(PACKAGE), "worlds", LaunchConfiguration("world")]
        )
        gui = LaunchConfiguration("gui")
        engine = LaunchConfiguration("physics_engine")
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"])
            ),
            launch_arguments={
                "gz_args": [
                    world,
                    " -r",
                    # gui:=false runs the server alone, which is what the test harness wants
                    PythonExpression(
                        [
                            "'' if '",
                            gui,
                            "'.lower() in ('true', '1') else ' -s --headless-rendering'",
                        ]
                    ),
                    PythonExpression(
                        [
                            "'' if '",
                            engine,
                            "' == '' else ' --physics-engine ' + '",
                            engine,
                            "'",
                        ]
                    ),
                ],
                "on_exit_shutdown": "true",
            }.items(),
        )

    @staticmethod
    def _bridge():
        share = get_package_share_directory(PACKAGE)
        return Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            output="screen",
            parameters=[
                {"config_file": os.path.join(share, "config", "bridge.yaml"), "use_sim_time": True}
            ],
        )

    @staticmethod
    def _spawn():
        return Node(
            package="ros_gz_sim",
            executable="create",
            output="screen",
            arguments=[
                "-topic",
                "robot_description",
                "-name",
                "rover",
                "-x",
                LaunchConfiguration("x"),
                "-y",
                LaunchConfiguration("y"),
                "-z",
                LaunchConfiguration("z"),
                "-Y",
                LaunchConfiguration("yaw"),
            ],
        )

    @staticmethod
    def _spawner(name, *extra):
        return Node(
            package="controller_manager",
            executable="spawner",
            output="screen",
            arguments=[name, "--controller-manager", "/controller_manager", *extra],
        )

    def _chain(self, spawn):
        """Each controller starts when the process before it has exited.

        Controllers can only be spawned once the model, and with it the controller manager,
        exists inside the simulator.
        """
        # the simulator's joints under a name of their own, which the adapter and the model read
        jsb = self._spawner(
            "joint_state_broadcaster", "--controller-ros-args", "-r joint_states:=gz/joint_states"
        )
        coupling = self._spawner("rocker_coupling_controller")
        # effort controllers: the drive stack's PIDs are the only control law of the driven joints
        drive = [self._spawner("steer_pid_controller"), self._spawner("wheel_pid_controller")]
        holds = self._suspension_holds()
        return [
            RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
            RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[coupling, holds])),
            RegisterEventHandler(OnProcessExit(target_action=holds, on_exit=drive)),
        ]

    @staticmethod
    def _suspension_holds():
        """A process that ends when the suspension holds.

        The suspension records its rest pose before anything drives the wheels: motor torque on a
        free suspension twists it, and that twisted pose would be held. It publishes only once it
        holds, so the first message on `holding` is the signal to start the drive controllers.
        """
        return ExecuteProcess(
            cmd=[
                "ros2",
                "topic",
                "echo",
                "--once",
                "--qos-durability",
                "transient_local",
                "--qos-reliability",
                "reliable",
                "/rocker_coupling_controller/holding",
                # with the type it waits for the topic, without it the echo fails before it exists
                "std_msgs/msg/Bool",
            ],
            output="log",
        )


def generate_launch_description():
    """Entry point of ros2 launch."""
    return GazeboLaunch().description()
