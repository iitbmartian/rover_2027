"""Start the drive stack for one target: the real rover, the Gazebo simulator or Unity.

ros2 launch rover_bringup mobility.launch.py domain:=real
ros2 launch rover_bringup mobility.launch.py domain:=gazebo include_sim:=true input:=keyboard
ros2 launch rover_bringup mobility.launch.py domain:=unity input:=keyboard
ros2 launch rover_bringup mobility.launch.py domain:=unity estimation:=true
ros2 launch rover_bringup mobility.launch.py domain:=unity unity_control:=effort \\
    lockstep:=true link:=rover

The nodes are the same everywhere. Only the adapter and its settings file change, both in the
target's package: rover_gazebo, rover_unity or rover_actuators. The mock target has its own
launch, rover_fakes mock.launch.py.

Every target also runs the e-stop (rover_safety), twist_mux (config/mux.yaml: cmd_vel_teleop and
cmd_vel_nav into cmd_vel) and model_joints (joint_states of the model). robot_state_publisher runs
here, except for gazebo, where sim.launch.py starts it with the simulator's model. The transform
odom -> base_footprint is wheel_odometry's where no state estimator runs (publish_tf in the
target's file). The real rover's adapter is two nodes, drive_actuator in
rover_actuators and drive_sensor in rover_sensors, in one process (drive_adapter), each with the
real_drive.yaml and directions.yaml of its package. Parameters load in
the order rover_limits.yaml, the drive node's own file in rover_drive_control, the domain's file,
(real) directions.yaml, extra_params. The teleop and e-stop nodes take the domain's file, (real)
directions.yaml and extra_params too. The drive nodes use placeholder names, mapped by
rover_drive_control config/names.yaml; config/names.yaml here renames the exact names.
"""

import os
import tempfile
from dataclasses import dataclass

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue
from rover_drive_control.settings import NODE_FILES, PackageFiles
from rover_node_kit.launch.settings_files import SettingsFiles

# the real adapter's two packages: it sends from one and reads in the other
ADAPTERS = "rover_actuators"
SENSORS = "rover_sensors"
ESTOP_RESPAWN_DELAY = 1.0  # s
MUX_RESPAWN_DELAY = 1.0  # s


@dataclass(frozen=True)
class Target:
    """The adapter of one domain: its package, its settings file in config/ and its clock.

    Target("rover_unity", "unity_adapter.py", "unity_adapter", "drive/adapter.yaml", False)
    """

    package: str
    executable: str
    node: str
    settings: str
    sim_time: bool
    odometry: bool = False  # whether publish_odom:=auto starts wheel_odometry


DOMAINS = {
    "gazebo": Target(
        "rover_gazebo", "gazebo_adapter.py", "gazebo_adapter", "drive/adapter.yaml", True
    ),
    "real": Target(
        ADAPTERS, "drive_actuator", "drive_actuator", "real_drive.yaml", False, odometry=True
    ),
    "unity": Target(
        "rover_unity",
        "unity_adapter.py",
        "unity_adapter",
        "drive/adapter.yaml",
        False,
        odometry=True,
    ),
}
UNITY_MODES = ["setpoint", "effort", "twist"]
FLAG = ["true", "false", "True", "False", "1", "0"]
ARGUMENTS = [  # name, default, choices, description
    ("domain", None, list(DOMAINS), "what the stack drives"),
    ("input", "none", ["keyboard", "keyboard_terminal", "joy", "none"], "who drives"),
    ("include_sim", "false", FLAG, "gazebo: also start the simulator"),
    ("world", "empty_world.sdf", None, "world when include_sim is true"),
    ("gui", "true", FLAG, "simulator window when include_sim is true"),
    (
        "publish_odom",
        "auto",
        ["auto", *FLAG],
        "wheel odometry on mobility/wheel_odom; auto is true for every target but gazebo",
    ),
    ("use_sim_time", "auto", ["auto", *FLAG], "auto is true for gazebo only"),
    ("extra_params", "", None, "one more parameter file, loaded last"),
    ("actuator_directions", "", None, "real: in place of rover_actuators config/directions.yaml"),
    ("sensor_directions", "", None, "real: in place of rover_sensors config/directions.yaml"),
    ("names", "", None, "a file renaming some topics of config/names.yaml"),
    ("keyboard_prefix", "gnome-terminal --wait --", None, "terminal for keyboard_terminal"),
    (
        "unity_control",
        "setpoint",
        UNITY_MODES,
        "unity: setpoint (Unity runs the wheel loops), effort (they run here) or twist (Unity "
        "follows cmd_vel)",
    ),
    ("lockstep", "false", FLAG, "unity effort mode: Unity steps only when answered, /clock is its"),
    (
        "link",
        "",
        None,
        "lockstep: the rover link to emulate, rover_unity config/links/<name>.yaml",
    ),
    ("estimation", "false", FLAG, "unity: also start the position filter (rover_ekf) with the IMU"),
    ("start_endpoint", "true", FLAG, "unity: also start the ROS-TCP endpoint"),
    ("ros_ip", "127.0.0.1", None, "unity: bind address of the endpoint"),
]


def share(package, *parts):
    return os.path.join(get_package_share_directory(package), *parts)


def limits_file():
    return share("rover_description", "config", "rover_limits.yaml")


def raised_limits(limits, files):
    """What the files set above the shared limits (below, for a turn radius)."""
    with open(limits) as f:
        shared = yaml.safe_load(f)["/**"]["ros__parameters"]
    found = []
    for path in files:
        with open(path) as f:
            blocks = yaml.safe_load(f) or {}
        for node, block in blocks.items():
            for name, value in ((block or {}).get("ros__parameters") or {}).items():
                if name not in shared:
                    continue
                looser = value < shared[name] if name.startswith("min_") else value > shared[name]
                if looser:
                    found.append(f"{path}: {node} {name} {value}, the limit is {shared[name]}")
    return found


def remappings(extra=""):
    """(name in the code, name to use) for what config/names.yaml, then extra, renames."""
    names = {}
    for path in [share("rover_bringup", "config", "names.yaml"), extra]:
        if not path:
            continue
        with open(path) as f:
            given = yaml.safe_load(f)["names"]
        unknown = sorted(set(given) - set(names)) if names else []
        if unknown:
            raise RuntimeError(f"{path}: not a name of the drive stack: {', '.join(unknown)}")
        names.update(given)
    return [(old, new) for old, new in names.items() if old != new]


def node_file(node, values):
    """A parameter file for one node. A node's own block of a file beats a "/**" block and -p."""
    with tempfile.NamedTemporaryFile("w", prefix="mobility_", suffix=".yaml", delete=False) as f:
        yaml.safe_dump({node: {"ros__parameters": values}}, f)
    return f.name


def teleop_files(overrides):
    """The parameter files of every operator input node, the target's own (overrides) last."""
    config = ["names.yaml", "contexts/drive.yaml", "devices/xbox.yaml", "devices/keyboard.yaml"]
    files = [limits_file(), *(share("rover_teleop", "config", name) for name in config)]
    return files + [share("rover_joy", "config", "joy.yaml"), *overrides]


def teleop(kind, prefix, overrides, remaps):
    """The operator input nodes. They run on wall time in every domain."""
    files = [*teleop_files(overrides), {"use_sim_time": False}]

    def node(package, executable, name, **extra):
        return Node(
            package=package,
            executable=executable,
            name=name,
            output="screen",
            parameters=files,
            remappings=remaps,
            **extra,
        )

    if kind == "keyboard":
        return [node("rover_teleop", "teleop_rover_gui", "teleop_rover_gui")]
    if kind == "keyboard_terminal":
        return [node("rover_teleop", "teleop_rover", "teleop_rover", prefix=prefix or None)]
    if kind == "joy":
        return [
            node("joy", "joy_node", "joy_node"),
            node("rover_teleop", "teleop_joy", "teleop_joy"),
        ]
    return []


def drive_settings(drive, name, params, remaps):
    """(parameter files, remappings) of a node. A drive node gets its own file under the target's
    and its placeholder names; any other node gets what it was given."""
    if name not in NODE_FILES:
        return params, remaps
    files = [params[0], drive.config(NODE_FILES[name]), *params[1:]]
    return files, drive.remappings(name, remaps) + remaps


def real_files(domain, params, value):
    """The real adapter: adds its directions file to params and returns, for the reading half, each
    of the actuator's files -> its package's in that place. Empty for the other targets."""
    if domain != "real":
        return {}
    settings = DOMAINS[domain].settings
    sent = value("actuator_directions") or share(ADAPTERS, "config", "directions.yaml")
    read = value("sensor_directions") or share(SENSORS, "config", "directions.yaml")
    reading = {params[-1]: share(SENSORS, "config", settings), sent: read}
    for path, package in ((sent, ADAPTERS), (read, SENSORS)):
        SettingsFiles.refuse_unknown_settings(path, share(package, "config", "directions.yaml"))
    params.append(sent)
    return reading


def setup(context, targets=DOMAINS):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    def on(name):
        return value(name).lower() in ("true", "1")

    domain = value("domain")
    target = targets[domain]
    adapter, sim_time = target.node, target.sim_time
    # unity: the wheel loops run in Unity (setpoint), here (effort), or Unity follows cmd_vel
    mode = value("unity_control") if domain == "unity" else "effort"
    stepped, synced = lockstep(on("lockstep"), domain, mode, value("link"))
    sim_time = sim_time or stepped is not None
    if value("use_sim_time") != "auto":
        sim_time = on("use_sim_time")
    params = [limits_file(), share(target.package, "config", target.settings)]
    drive = PackageFiles()
    SettingsFiles.refuse_renamed_nodes(
        value(name) for name in ("extra_params", "actuator_directions", "sensor_directions")
    )
    reading = real_files(domain, params, value)
    if value("extra_params"):
        params.append(value("extra_params"))
    drive_files = [drive.config(name) for name in NODE_FILES.values()]
    raised = raised_limits(params[0], drive_files + params[1:] + list(reading.values()))
    if raised:
        raise RuntimeError("a settings file may only lower a limit: " + "; ".join(raised))
    overrides = params[1:]  # the domain's file, directions and extra_params
    params.append({"use_sim_time": sim_time})
    remaps = remappings(value("names"))

    # real: the nodes at the CAN side take their topic names from the one file of them
    can_names = [share("rover_can", "config", "can_topics.yaml")] if domain == "real" else []

    def node(package, executable, name, extra=None, **options):
        names_file = can_names if name == adapter else []
        files, renames = drive_settings(drive, name, names_file + params, remaps)
        return Node(
            package=package,
            executable=executable,
            name=name,
            output="screen",
            parameters=files + ([extra] if extra else []),
            remappings=renames,
            **options,
        )

    sent = node_file("unity_adapter", {"publish_effort": False}) if mode != "effort" else stepped
    actions = []
    if domain == "gazebo" and on("include_sim"):
        source = PythonLaunchDescriptionSource(share("rover_bringup", "launch", "sim.launch.py"))
        # the stack and the teleop are started here, so the simulator launch starts neither
        arguments = {
            "world": value("world"),
            "gui": value("gui"),
            "drive_stack": "false",
            "teleop": "false",
            "teleop_gui": "false",
        }
        include = IncludeLaunchDescription(source, launch_arguments=arguments.items())
        actions.append(GroupAction(actions=[include], scoped=True, forwarding=False))
    if domain == "unity" and on("start_endpoint"):
        source = PythonLaunchDescriptionSource(share("rover_unity", "launch", "endpoint.launch.py"))
        actions.append(
            IncludeLaunchDescription(source, launch_arguments={"ros_ip": value("ros_ip")}.items())
        )
    actions += estimation(on("estimation"), domain, sim_time, remaps)
    actions.append(mux(remaps))
    if domain != "gazebo":  # sim.launch.py starts it with the simulator's own model
        actions.append(robot_model(sim_time, remaps))
    actions.append(node("rover_drive_control", "model_joints", "model_joints"))
    # the real rover's two adapter nodes are one process
    both = real_adapter(can_names + params, reading, remaps) if reading else None
    actions.append(both or node(target.package, target.executable, adapter, sent))
    # the owner of safety/estop, on every target and with or without a teleop; wall time, since
    # the hold-off is a person's timing. Started again if it dies: the nodes that follow count the
    # silence as a stop, and the new one starts stopped, until a person releases it.
    estop_file = share("rover_safety", "config", "estop.yaml")
    actions.append(
        Node(
            package="rover_safety",
            executable="estop",
            name="estop",
            output="screen",
            # its own file under the target's, so a target or extra_params still wins
            parameters=[params[0], estop_file, *overrides, {"use_sim_time": False}],
            remappings=remaps,
            respawn=True,
            respawn_delay=ESTOP_RESPAWN_DELAY,
        )
    )
    if mode == "twist":
        return actions + teleop(value("input"), value("keyboard_prefix"), overrides, remaps)
    actions.append(node("rover_drive_control", "swerve_kinematics", "swerve_kinematics"))
    remote = node_file("wheel_controller", {"remote": True}) if mode == "setpoint" else synced
    actions.append(node("rover_drive_control", "wheel_controller", "wheel_controller", remote))
    if on("publish_odom") or (value("publish_odom") == "auto" and target.odometry):
        # a running state estimator owns odom -> base_footprint, else the target's file decides
        silent = node_file("wheel_odometry", {"publish_tf": False}) if on("estimation") else None
        actions.append(node("rover_drive_control", "wheel_odometry", "wheel_odometry", silent))
    return actions + teleop(value("input"), value("keyboard_prefix"), overrides, remaps)


def mux(remaps):
    """twist_mux, the one publisher of cmd_vel. On wall time, as the people and the teleop are."""
    renamed = dict(remaps).get("cmd_vel", "cmd_vel")
    return Node(
        package="twist_mux",
        executable="twist_mux",
        name="twist_mux",
        output="screen",
        parameters=[share("rover_bringup", "config", "mux.yaml"), {"use_sim_time": False}],
        remappings=[("cmd_vel_out", renamed), *remaps],
        respawn=True,
        respawn_delay=MUX_RESPAWN_DELAY,
    )


def robot_model(sim_time, remaps):
    """robot_state_publisher: the frames of the rover model under base_footprint."""
    model = share("rover_description", "urdf", "rover.urdf.xacro")
    description = ParameterValue(Command(["xacro ", model]), value_type=str)
    return Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": description, "use_sim_time": sim_time}],
        remappings=remaps,
    )


def real_adapter(params, reading, remaps):
    """The real adapter: drive_actuator and drive_sensor in one process (drive_adapter). Each of
    the actuator's files is followed by rover_sensors' in its place (reading); their blocks name
    one node each. No name here: it would rename both nodes."""
    files = []
    for path in params:  # params also holds a dict (use_sim_time)
        files.append(path)
        if isinstance(path, str) and path in reading:
            files.append(reading[path])
    return Node(
        package="rover_bringup",  # the process that joins the two packages
        executable="drive_adapter",
        output="screen",
        parameters=files,
        remappings=remaps,
    )


def lockstep(wanted, domain, mode, link):
    """The adapter's and the controller's settings files for lockstep, (None, None) without."""
    if not wanted:
        if link:
            raise RuntimeError("link:= needs lockstep:=true")
        return None, None
    if domain != "unity" or mode != "effort":
        raise RuntimeError("lockstep:=true is for domain:=unity unity_control:=effort")
    values = {}
    if link:
        path = share("rover_unity", "config", "links", f"{link}.yaml")
        if not os.path.exists(path):
            raise RuntimeError(f"link:={link}: no such file {path}")
        with open(path) as f:
            values = yaml.safe_load(f)["unity_adapter"]["ros__parameters"]
    # the adapter makes /clock, so it runs on wall time itself
    adapter = node_file("unity_adapter", {**values, "lockstep": True, "use_sim_time": False})
    return adapter, node_file("wheel_controller", {"sync_to_feedback": True})


def estimation(wanted, domain, sim_time, remaps):
    """The position filter beside the drive stack. Gazebo has it in pipeline.launch.py."""
    if not wanted:
        return []
    if domain != "unity":
        raise RuntimeError("estimation:=true is for domain:=unity, Gazebo uses pipeline.launch.py")
    source = PythonLaunchDescriptionSource(share("rover_ekf", "launch", "ekf.launch.py"))
    arguments = {"use_imu": "true", "use_sim_time": "true" if sim_time else "false"}
    filtered = IncludeLaunchDescription(source, launch_arguments=arguments.items())
    renames = [SetRemap(src=old, dst=new) for old, new in remaps]
    return [GroupAction(actions=[*renames, filtered], scoped=True)]


def declared_arguments(targets=DOMAINS, default=None):
    """The launch arguments, with domain limited to the given targets; no default means required."""
    arguments = []
    for name, value, choices, text in ARGUMENTS:
        if name == "domain":
            value, choices = default, list(targets)
        arguments.append(
            DeclareLaunchArgument(name, default_value=value, choices=choices, description=text)
        )
    return arguments


def generate_launch_description():
    arguments = declared_arguments()
    return LaunchDescription([*arguments, OpaqueFunction(function=setup)])
