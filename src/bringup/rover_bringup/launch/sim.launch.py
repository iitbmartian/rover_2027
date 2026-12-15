"""Start the rover in Gazebo with its controllers, the drive stack and, if asked, a keyboard teleop.

ros2 launch rover_bringup sim.launch.py world:=flat.sdf gui:=false teleop_gui:=false
ros2 launch rover_bringup sim.launch.py rover_model:=v82 world:=marsyard.sdf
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
from rover_motor_model.motor_model import MotorModel
from rover_motor_model.motor_settings import DRIVE_MOTOR, STEER_MOTOR, MotorParams

PKG = "rover_gazebo"
DESCRIPTION = "rover_description"
TELEOP = "rover_teleop"
# the model file of each rover below rover_description/urdf, and what only v82 passes to xacro
MODELS = {
    "old": (("rover.urdf.xacro",), ""),
    "v82": (("v82", "rover_v82.urdf"), " sim_parts:=true"),
}


def mobility_launch():
    """mobility.launch.py as a module: the topic names and the teleop nodes are its own."""
    share = get_package_share_directory("rover_bringup")
    path = os.path.join(share, "launch", "mobility.launch.py")
    spec = importlib.util.spec_from_file_location("mobility_launch", path)
    mobility = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mobility)
    return mobility


def back_emf(settings):
    """The xacro arguments that put the motors' back-EMF into the joints of the model."""
    with open(settings) as f:
        adapter = yaml.safe_load(f)["gazebo_adapter"]["ros__parameters"]
    out = []
    for name, defaults in (("drive", DRIVE_MOTOR), ("steer", STEER_MOTOR)):
        motor = MotorParams(**{**vars(defaults), **adapter.get(f"{name}_motor", {})})
        damping = (
            MotorModel.back_emf_damping(motor) if adapter.get("back_emf_in_physics", True) else 0.0
        )
        out += [f" {name}_back_emf:={damping}"]
    return out


def rocker_damping(settings):
    """The xacro argument for the damping of the suspension joints."""
    with open(settings) as f:
        return f" rocker_damping:={float(yaml.safe_load(f)['rocker_damping'])}"


def rover_files(model):
    """The simulator's files of a rover: its drive settings, the controller settings it changes
    and its geometry, the last two empty for the old rover."""
    share = get_package_share_directory(PKG)
    if model == "old":
        return os.path.join(share, "config", "gazebo_drive.yaml"), "", ""
    geometry = os.path.join(
        get_package_share_directory(DESCRIPTION), "config", model, "rover_kinematics.yaml"
    )
    return (
        os.path.join(share, "config", f"gazebo_drive_{model}.yaml"),
        os.path.join(share, "config", f"controllers_{model}.yaml"),
        geometry,
    )


def _old_rover_arguments(model):
    """mass_scale and mesh_collision exist on the old model alone."""
    if model != "old":
        return []
    return [
        " mass_scale:=",
        LaunchConfiguration("mass_scale"),
        " mesh_collision:=",
        LaunchConfiguration("mesh_collision"),
    ]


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
        DeclareLaunchArgument("mass_scale", default_value="1.0"),
        DeclareLaunchArgument("mesh_collision", default_value="false"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument(
            "teleop", default_value="false", description="launch keyboard teleop in this terminal"
        ),
        DeclareLaunchArgument(
            "teleop_gui",
            default_value="auto",
            description="launch the Tkinter keyboard teleop window; auto is true unless teleop is "
            "true, and true together with teleop:=true is refused",
        ),
        DeclareLaunchArgument(
            "drive_stack",
            default_value="true",
            description="start the gazebo drive stack, false when the caller starts it",
        ),
        DeclareLaunchArgument(
            "names",
            default_value="",
            description="a file renaming some topics of configs/mobility/names.yaml",
        ),
        DeclareLaunchArgument(
            "rover_model", default_value="old", choices=list(MODELS), description="which rover"
        ),
        DeclareLaunchArgument("x", default_value="0.0"),
        DeclareLaunchArgument("y", default_value="0.0"),
        DeclareLaunchArgument("z", default_value="0.02"),
        DeclareLaunchArgument("yaw", default_value="0.0"),
    ]

    controllers_file = os.path.join(share, "config", "controllers.yaml")
    # the simulator's own settings, so that its teleop keeps to the same top speeds
    target = rover_files("old")[0]

    def description(context):
        model = LaunchConfiguration("rover_model").perform(context)
        file, extra = MODELS[model]
        robot_description = ParameterValue(
            Command(
                [
                    "xacro ",
                    PathJoinSubstitution([FindPackageShare(DESCRIPTION), "urdf", *file]),
                    extra,
                    " sim:=",
                    LaunchConfiguration("sim"),
                    " controllers_file:=",
                    controllers_file,
                    *back_emf(target),  # v82 changes gains alone
                    rocker_damping(os.path.join(share, "config", "model.yaml")),
                    *_old_rover_arguments(model),
                ]
            ),
            value_type=str,
        )
        return [
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[{"robot_description": robot_description, "use_sim_time": True}],
                output="screen",
            )
        ]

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

    rsp = OpaqueFunction(function=description)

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

    # the simulator's joints under a target name: joint_states belongs to model_joints
    jsb = spawner(
        "joint_state_broadcaster", "--controller-ros-args", "-r joint_states:=gz/joint_states"
    )

    def coupling(model):
        _, settings, geometry = rover_files(model)
        if model == "old":
            return spawner("rocker_coupling_controller")
        return spawner(
            "rocker_coupling_controller",
            "--param-file",
            settings,
            # with "=": spawner would read a separate "-p ..." as its own --param-file
            f"--controller-ros-args=-p kinematics_file:={geometry}",
        )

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
            "rover_model": LaunchConfiguration("rover_model"),
        }.items(),
    )

    # The terminal teleop needs this terminal's keys, so it runs through ros2 run, not as a Node.
    # Both teleops send cmd_vel_teleop; twist_mux of the drive stack passes it on.
    def teleop(remaps):
        rules = [part for old, new in remaps for part in ("-r", f"{old}:={new}")]
        files = mobility_launch().teleop_files([target])
        return ExecuteProcess(
            cmd=["ros2", "run", TELEOP, "teleop_rover", "--ros-args"]
            + [part for path in files for part in ("--params-file", path)]
            + rules,
            output="screen",
        )

    # the Tkinter window: it needs a display, no terminal
    def teleop_gui(remaps):
        mobility = mobility_launch()
        return mobility.include(
            TELEOP,
            "teleop.launch.py",
            input="keyboard",
            params=target,
            names=mobility.names_file(remaps),
            use_sim_time="false",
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

        terminal = arg("teleop") in ("true", "1")
        gui = arg("teleop_gui")
        window = gui in ("true", "1") or (gui == "auto" and not terminal)
        if terminal and window:
            # two operators would both send cmd_vel_teleop and both ask the brake
            raise RuntimeError(
                "teleop:=true and teleop_gui:=true start two operator inputs; choose one of them"
            )
        on_exit = [coupling(arg("rover_model")), suspension_holds]
        remaps = mobility_launch().remappings(LaunchConfiguration("names").perform(context))
        if terminal:
            on_exit.append(teleop(remaps))
        if window:
            on_exit.append(teleop_gui(remaps))
        return [RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=on_exit))]

    after_jsb = OpaqueFunction(function=register_after_jsb)

    drive = GroupAction(
        actions=[stack],
        scoped=True,
        forwarding=False,
        # what the include reads from here, since nothing is forwarded
        launch_configurations={
            "names": LaunchConfiguration("names"),
            "rover_model": LaunchConfiguration("rover_model"),
        },
        condition=IfCondition(LaunchConfiguration("drive_stack")),
    )

    return LaunchDescription(
        [*args, gz, bridge, spawn, after_spawn, after_jsb, rsp, drive_after_suspension, drive]
    )
