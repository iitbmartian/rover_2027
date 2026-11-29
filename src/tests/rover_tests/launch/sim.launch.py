"""Start the rover in Gazebo with its controllers and nodes, for the simulation tests.

ros2 launch rover_tests sim.launch.py world:=flat.sdf gui:=false

This is the test setup. The launch files for driving the rover belong to rover_bringup.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

ARGUMENTS = {
    "world": ("flat.sdf", "file in rover_gazebo/worlds/"),
    "gui": ("true", "false runs the server alone"),
    "suspension": ("torque", "'torque', or 'mimic' with the Bullet Featherstone engine"),
    "physics_engine": ("", "gz sim --physics-engine value, empty keeps DART"),
}


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    gazebo = get_package_share_directory("rover_gazebo")
    description = get_package_share_directory("rover_description")
    mimic = arg("suspension") == "mimic"
    controllers = "controllers_mimic.yaml" if mimic else "controllers.yaml"
    params = os.path.join(gazebo, "config", "rover_control.yaml")
    robot_description = ParameterValue(
        Command(
            [
                "xacro ",
                os.path.join(description, "urdf", "rover.urdf.xacro"),
                " suspension:=",
                arg("suspension"),
                " controllers_file:=",
                os.path.join(gazebo, "config", controllers),
            ]
        ),
        value_type=str,
    )

    gz_args = [os.path.join(gazebo, "worlds", arg("world")), " -r"]
    if arg("gui").lower() not in ("true", "1"):
        gz_args.append(" -s --headless-rendering")
    if arg("physics_engine"):
        gz_args.append(" --physics-engine " + arg("physics_engine"))
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": "".join(gz_args), "on_exit_shutdown": "true"}.items(),
    )

    def node(package, executable, **kwargs):
        return Node(package=package, executable=executable, output="screen", **kwargs)

    def spawner(name, *extra):
        arguments = [name, "--controller-manager", "/controller_manager", *extra]
        return node("controller_manager", "spawner", arguments=arguments)

    def rover_node(executable, name):
        return node("rover_gazebo", executable, name=name, parameters=[params])

    publisher = node(
        "robot_state_publisher",
        "robot_state_publisher",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
    )
    spawn = node(
        "ros_gz_sim",
        "create",
        arguments=["-topic", "robot_description", "-name", "rover", "-z", "0.02"],
    )
    bridge = node(
        "ros_gz_bridge",
        "parameter_bridge",
        parameters=[
            {"config_file": os.path.join(gazebo, "config", "bridge.yaml"), "use_sim_time": True}
        ],
    )
    states = spawner("joint_state_broadcaster")
    # the explicit_pid controllers are loaded inactive, the kinematics node switches to them
    rest = [
        spawner("steer_controller"),
        spawner("wheel_controller"),
        spawner("rocker_coupling_controller"),
        spawner("steer_pid_controller", "--inactive"),
        spawner("wheel_pid_controller", "--inactive"),
        rover_node("rover_kinematics_node.py", "rover_kinematics"),
        rover_node("rocker_hold_node.py", "rocker_hold")
        if mimic
        else rover_node("rocker_coupling_node.py", "rocker_coupling"),
        rover_node("control_node.py", "explicit_pid_control"),
    ]
    # controllers can only be spawned once the model, and with it the controller manager, exists
    return [
        gz,
        publisher,
        bridge,
        spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[states])),
        RegisterEventHandler(OnProcessExit(target_action=states, on_exit=rest)),
    ]


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument(name, default_value=default, description=text)
        for name, (default, text) in ARGUMENTS.items()
    ]
    return LaunchDescription([*arguments, OpaqueFunction(function=setup)])
