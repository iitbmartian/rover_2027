"""Start the rover in Gazebo with its controllers, the drive stack and, if asked, a keyboard teleop.

ros2 launch rover_bringup sim.launch.py world:=flat.sdf gui:=false teleop_gui:=false
"""

import importlib.util
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetLaunchConfiguration,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from rover_actuators.motor import DRIVE_MOTOR, STEER_MOTOR, MotorParams, back_emf_damping
from rover_localization_base.base_settings import load_base, simulator_noise

PKG = "rover_gazebo"
DESCRIPTION = "rover_description"
TELEOP = "rover_mobility"


def remappings(extra):
    """The renamed topics of the drive stack, as mobility.launch.py reads them."""
    share = get_package_share_directory("rover_bringup")
    path = os.path.join(share, "launch", "mobility.launch.py")
    spec = importlib.util.spec_from_file_location("mobility_launch", path)
    mobility = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mobility)
    return mobility.remappings(extra)


def back_emf(settings):
    """The xacro arguments that put the motors' back-EMF into the joints of the model."""
    with open(settings) as f:
        adapter = yaml.safe_load(f)["gazebo_adapter"]["ros__parameters"]
    out = []
    for name, defaults in (("drive", DRIVE_MOTOR), ("steer", STEER_MOTOR)):
        motor = MotorParams(**{**vars(defaults), **adapter.get(f"{name}_motor", {})})
        damping = back_emf_damping(motor) if adapter.get("back_emf_in_physics", True) else 0.0
        out += [f" {name}_back_emf:={damping}"]
    return out


def rocker_damping(settings):
    """The xacro argument for the damping of the suspension joints."""
    with open(settings) as f:
        return f" rocker_damping:={float(yaml.safe_load(f)['rocker_damping'])}"


def sensor_noise(context):
    """The xacro arguments for the sensor noise of the simulator, from the localisation settings."""
    base = load_base(LaunchConfiguration("base_config_file").perform(context))
    noise = "".join(f" {name}:={value!r}" for name, value in simulator_noise(base).items())
    return [SetLaunchConfiguration("sensor_noise", noise)]


def generate_launch_description():
    share = get_package_share_directory(PKG)

    args = [
        DeclareLaunchArgument(
            "world",
            default_value="empty_world.sdf",
            description="file in rover_gazebo/worlds/: empty_world.sdf, "
            "flat.sdf, ledge.sdf, bars.sdf, "
            "marsyard.sdf",
        ),
        DeclareLaunchArgument(
            "sim",
            default_value="harmonic",
            description="'harmonic' or 'fortress'; picks plugin names",
        ),
        DeclareLaunchArgument(
            "physics_engine",
            default_value="",
            description="gz sim --physics-engine value, e.g. "
            "gz-physics-bullet-featherstone-plugin; "
            "empty keeps gz sim's own default (DART)",
        ),
        DeclareLaunchArgument(
            "base_config_file",
            default_value="",
            description="localisation settings that set the sensor noise, "
            "rover_localization_base/config/localization_base.yaml when empty",
        ),
        DeclareLaunchArgument("mass_scale", default_value="1.0"),
        DeclareLaunchArgument("mesh_collision", default_value="false"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument(
            "teleop", default_value="false", description="launch keyboard teleop in this terminal"
        ),
        DeclareLaunchArgument(
            "teleop_gui",
            default_value="true",
            description="launch the Tkinter keyboard teleop window",
        ),
        DeclareLaunchArgument(
            "drive_stack",
            default_value="true",
            description="start the gazebo drive stack, false when the caller starts it",
        ),
        DeclareLaunchArgument(
            "names",
            default_value="",
            description="a file renaming some topics of config/names.yaml",
        ),
        DeclareLaunchArgument("x", default_value="0.0"),
        DeclareLaunchArgument("y", default_value="0.0"),
        DeclareLaunchArgument("z", default_value="0.02"),
        DeclareLaunchArgument("yaw", default_value="0.0"),
    ]

    controllers_file = os.path.join(share, "config", "controllers.yaml")
    # the simulator's own settings, so that its teleop keeps to the same top speeds
    target = os.path.join(
        get_package_share_directory("rover_actuators"), "config", "gazebo_mobility.yaml"
    )
    teleop_params = os.path.join(get_package_share_directory(TELEOP), "config", "teleop.yaml")
    limits = os.path.join(get_package_share_directory(DESCRIPTION), "config", "rover_limits.yaml")

    robot_description = ParameterValue(
        Command(
            [
                "xacro ",
                PathJoinSubstitution([FindPackageShare(DESCRIPTION), "urdf", "rover.urdf.xacro"]),
                " sim:=",
                LaunchConfiguration("sim"),
                " mass_scale:=",
                LaunchConfiguration("mass_scale"),
                " mesh_collision:=",
                LaunchConfiguration("mesh_collision"),
                " controllers_file:=",
                controllers_file,
                *back_emf(target),
                rocker_damping(os.path.join(share, "config", "model.yaml")),
                LaunchConfiguration("sensor_noise"),
            ]
        ),
        value_type=str,
    )

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"])
        ),
        launch_arguments={
            "gz_args": [
                PathJoinSubstitution(
                    [FindPackageShare(PKG), "worlds", LaunchConfiguration("world")]
                ),
                " -r",
                # gui:=false runs the server alone, which is what the test harness wants
                PythonExpression(
                    [
                        "'' if '",
                        LaunchConfiguration("gui"),
                        "'.lower() in ('true', '1') else ' -s --headless-rendering'",
                    ]
                ),
                PythonExpression(
                    [
                        "'' if '",
                        LaunchConfiguration("physics_engine"),
                        "' == '' else ' --physics-engine ' + '",
                        LaunchConfiguration("physics_engine"),
                        "'",
                    ]
                ),
            ],
            "on_exit_shutdown": "true",
        }.items(),
    )

    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
        output="screen",
    )

    spawn = Node(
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

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        output="screen",
        parameters=[
            {"config_file": os.path.join(share, "config", "bridge.yaml"), "use_sim_time": True}
        ],
    )

    def spawner(name, *extra):
        return Node(
            package="controller_manager",
            executable="spawner",
            output="screen",
            arguments=[name, "--controller-manager", "/controller_manager", *extra],
        )

    jsb = spawner("joint_state_broadcaster")
    coupling_ctl = spawner("rocker_coupling_controller")
    # effort controllers: the drive stack's PIDs are the only control law of the driven joints
    steer_pid = spawner("steer_pid_controller")
    wheel_pid = spawner("wheel_pid_controller")

    # The suspension records its rest pose before anything drives the wheels: motor torque on a
    # free suspension twists it, and that twisted pose would be held. It publishes only once it
    # holds, so the first message on `holding` is the signal to start the drive controllers.
    suspension_holds = ExecuteProcess(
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
    drive_after_suspension = RegisterEventHandler(
        OnProcessExit(target_action=suspension_holds, on_exit=[steer_pid, wheel_pid])
    )

    # forwarding=False: the drive stack declares arguments of the same names, such as gui
    stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("rover_bringup"), "launch", "mobility.launch.py"]
            )
        ),
        launch_arguments={
            "domain": "gazebo",
            "include_sim": "false",
            "input": "none",
            "use_sim_time": "true",
            "names": LaunchConfiguration("names"),
        }.items(),
    )

    # The params file carries the keyboard feel, including the explicit-mode sweep
    # rate. Run teleop_rover.py by hand in a second terminal and it falls back to the
    # defaults declared in the script.
    def teleop(remaps):
        rules = [part for old, new in remaps for part in ("-r", f"{old}:={new}")]
        return ExecuteProcess(
            cmd=["ros2", "run", TELEOP, "teleop_rover", "--ros-args"]
            + ["--params-file", limits, "--params-file", teleop_params]
            + ["--params-file", target, *rules],
            output="screen",
        )

    # The Tkinter alternative: a small keyboard-focused window instead of the
    # launching terminal. Unlike teleop above it needs no TTY, just a display, so it's
    # spawned as an ordinary Node rather than ExecuteProcess. Reads real per-key
    # press/release events, so holding two keys together (e.g. W+A for an arc) is
    # reliable -- see teleop_rover_gui.py's docstring.
    def teleop_gui(remaps):
        return Node(
            package=TELEOP,
            executable="teleop_rover_gui",
            name="teleop_rover_gui",
            output="screen",
            parameters=[limits, teleop_params, target],
            remappings=remaps,
        )

    # Controllers can only be spawned once the model, and with it the controller
    # manager, exists inside the simulator.
    after_spawn = RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb]))

    # Which of the optional nodes to start is decided here, while this file's
    # launch arguments are still in scope, not by a condition on each node.
    # Those actions only run once jsb exits, and when this file is included
    # from a scoped GroupAction the group's scope has been
    # popped by then: a LaunchConfiguration evaluated that late raises "launch
    # configuration does not exist" and takes the launch down.
    def register_after_jsb(context):
        def arg(name):
            return LaunchConfiguration(name).perform(context).lower()

        on_exit = [coupling_ctl, suspension_holds]
        remaps = remappings(LaunchConfiguration("names").perform(context))
        if arg("teleop") in ("true", "1"):
            on_exit.append(teleop(remaps))
        if arg("teleop_gui") in ("true", "1"):
            on_exit.append(teleop_gui(remaps))
        return [RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=on_exit))]

    after_jsb = OpaqueFunction(function=register_after_jsb)

    drive = GroupAction(
        actions=[stack],
        scoped=True,
        forwarding=False,
        # what the include reads from here, since nothing is forwarded
        launch_configurations={"names": LaunchConfiguration("names")},
        condition=IfCondition(LaunchConfiguration("drive_stack")),
    )

    return LaunchDescription(
        args
        + [
            OpaqueFunction(function=sensor_noise),
            gz,
            rsp,
            bridge,
            spawn,
            after_spawn,
            after_jsb,
            drive_after_suspension,
            drive,
        ]
    )
