"""Start the drive stack for one target: the real rover, the Gazebo simulator or Unity.

ros2 launch rover_bringup mobility.launch.py domain:=real
ros2 launch rover_bringup mobility.launch.py domain:=real can:=true
ros2 launch rover_bringup mobility.launch.py domain:=gazebo include_sim:=true input:=keyboard
ros2 launch rover_bringup mobility.launch.py domain:=unity input:=keyboard
ros2 launch rover_bringup mobility.launch.py domain:=unity estimation:=true
ros2 launch rover_bringup mobility.launch.py domain:=real can:=true input:=joy arm:=true
ros2 launch rover_bringup mobility.launch.py domain:=unity unity_control:=effort \\
    lockstep:=true link:=rover
ros2 launch rover_bringup mobility.launch.py domain:=gazebo include_sim:=true control_mode:=dynamic
ros2 launch rover_bringup mobility.launch.py domain:=gazebo include_sim:=true autotune:=true

The nodes are the same everywhere. Only the adapter and its settings file change, both in the
target's package: rover_gazebo, rover_unity or rover_actuators. The mock target has its own
launch, rover_fakes mock.launch.py.

This file only composes: it decides the files, names and clock of each part, and includes the launch
file of the package that owns the nodes (rover_safety safety.launch.py, rover_drive_control
mobility_nodes.launch.py, rover_teleop teleop.launch.py, rover_description description.launch.py,
with arm:=true rover_arm_control arm_nodes.launch.py, and the target's adapter launch), and with
domain:=real can:=true the CAN system: rover_can can.launch.py, rover_actuators actuators.launch.py
and rover_sensors sensors.launch.py. The arguments each of them takes are those of NodeSettings in
rover_node_kit. twist_mux
(configs/mobility/mux.yaml) and the real adapter, which joins two packages in one process, are
started here.

Every target also runs the brake (rover_safety), twist_mux (configs/mobility/mux.yaml:
cmd_vel_teleop and cmd_vel_nav into cmd_vel) and model_joints (joint_states of the model).
robot_state_publisher runs here, except for gazebo, where sim.launch.py starts it with the
simulator's model. The transform odom -> base_footprint is wheel_odometry's where no state
estimator runs (publish_tf in the target's file). The real rover's adapter is two nodes,
drive_actuator in rover_actuators and drive_sensor in rover_sensors, in one process
(drive_adapter), with the one file configs/mobility/targets/real_drive.yaml and the
directions.yaml of each package. Parameters load in the order configs/mobility/limits.yaml, the
drive node's own file in configs/mobility/nodes, the domain's file, (real) directions.yaml,
extra_params, the clock (use_sim_time), then the files
this launch writes for a value that has to win: remote for the wheel loops and the health node,
control_mode for the wheel loops when control_mode:= is given, gain_changes for them with
autotune:=true,
publish_tf false for the odometry, the lockstep settings, publish_effort false for the Unity
adapter. The teleop and brake nodes take the domain's file, (real) directions.yaml,
extra_params and the clock. The drive nodes use placeholder names, mapped by
rover_drive_control config/names.yaml; configs/mobility/names.yaml renames the exact names.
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
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from rover_configs import ConfigFiles, PlainYaml
from rover_drive_control.settings import NODE_FILES, PackageFiles
from rover_node_kit.launch.settings_files import SettingsFiles
from rover_teleop.launching.teleop_files import TeleopFiles

# the real adapter's two packages: it sends from one and reads in the other
ADAPTERS = "rover_actuators"
SENSORS = "rover_sensors"
MUX_RESPAWN_DELAY = 1.0  # s
# the require_health and health_timeout of drive_sensor, below configs/
BOARD_HEALTH_FILE = "mobility/board_health.yaml"


@dataclass(frozen=True)
class Target:
    """The adapter of one domain: its package, its settings file and its clock.

    The settings file is in config/ of the package, or below configs/ (the folder `configs`) for a
    target whose file is tuned by people, as the real rover's.

    Target("rover_unity", "unity_adapter.py", "unity_adapter", "unity_drive.yaml", False)
    """

    package: str
    executable: str
    node: str
    settings: str
    sim_time: bool
    odometry: bool = False  # whether publish_odom:=auto starts wheel_odometry
    launch_file: str = "adapter.launch.py"  # the package's launch file for the adapter
    launch_arguments: tuple = ()  # of (name, value) that file needs besides the settings
    configs: str = ""  # folder below configs/ of the settings file, "" for config/ of the package

    def file(self):
        """Path of the settings file, as a string."""
        if self.configs:
            return str(ConfigFiles().path(f"{self.configs}/{self.settings}"))
        return share(self.package, "config", self.settings)


DOMAINS = {
    "gazebo": Target(
        "rover_gazebo", "gazebo_adapter.py", "gazebo_adapter", "gazebo_drive.yaml", True
    ),
    "real": Target(
        ADAPTERS,
        "drive_actuator",
        "drive_actuator",
        "real_drive.yaml",
        False,
        odometry=True,
        configs="mobility/targets",
    ),
    "unity": Target(
        "rover_unity",
        "unity_adapter.py",
        "unity_adapter",
        "unity_drive.yaml",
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
    (
        "extra_params",
        "",
        None,
        "one more parameter file, loaded after the target's files; the clock and the files this "
        "launch writes (remote, publish_tf false, lockstep) follow it",
    ),
    ("actuator_directions", "", None, "real: in place of rover_actuators config/directions.yaml"),
    ("sensor_directions", "", None, "real: in place of rover_sensors config/directions.yaml"),
    (
        "can",
        "false",
        FLAG,
        "real: also start the CAN system, as rover_can can.launch.py with rover_actuators "
        "actuators.launch.py and rover_sensors sensors.launch.py beside it",
    ),
    (
        "can_channel",
        "",
        None,
        "real with can: the channel argument of can.launch.py, empty: configs/can",
    ),
    ("names", "", None, "a file renaming some topics of configs/mobility/names.yaml"),
    (
        "drive_nodes",
        "",
        None,
        "the drive nodes to start, commas, empty: all the target runs. "
        "wheel_controller,mobility_health runs the loops on setpoints sent by another program "
        "(tools/pi/bench_gui.py), with no swerve_kinematics",
    ),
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
    (
        "arm",
        "false",
        FLAG,
        "also start the arm controls (rover_arm_control arm_nodes.launch.py): arm/jog of the "
        "teleop becomes the arm board commands",
    ),
    (
        "autotune",
        "false",
        FLAG,
        "run the PID auto tuner (configs/mobility/nodes/autotune.yaml) in place of "
        "swerve_kinematics, with gain_changes true on wheel_controller; stop the stack after the "
        "tuner's report",
    ),
    (
        "control_mode",
        "file",
        ["file", "classic", "dynamic"],
        "wheel loops: file keeps control_mode of loops.yaml and the target's file; classic or "
        "dynamic (the add-ons of configs/mobility/nodes/dynamic.yaml) sets it",
    ),
    ("start_endpoint", "true", FLAG, "unity: also start the ROS-TCP endpoint"),
    ("ros_ip", "127.0.0.1", None, "unity: bind address of the endpoint"),
]


def share(package, *parts):
    return os.path.join(get_package_share_directory(package), *parts)


def limits_file():
    return str(ConfigFiles().path("mobility/limits.yaml"))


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
    """(name in the code, name to use) for what configs/mobility/names.yaml, then extra, renames."""
    names = {}
    for path in [ConfigFiles().path("mobility/names.yaml"), extra]:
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
        yaml.dump({node: {"ros__parameters": values}}, f, Dumper=PlainYaml)
    return f.name


def teleop_files(overrides):
    """The parameter files of every operator input node, the target's own (overrides) last."""
    return TeleopFiles().list(overrides)


def real_files(domain, params, value):
    """The real adapter: adds the directions file of rover_actuators to params and returns the one
    of rover_sensors, which only the adapter process loads. '' for the other targets."""
    if domain != "real":
        return ""
    sent = value("actuator_directions") or share(ADAPTERS, "config", "directions.yaml")
    read = value("sensor_directions") or share(SENSORS, "config", "directions.yaml")
    for path, package in ((sent, ADAPTERS), (read, SENSORS)):
        SettingsFiles.refuse_unknown_settings(path, share(package, "config", "directions.yaml"))
    params.append(sent)
    return read


def flag(on):
    return "true" if on else "false"


def include(package, launch_file, **arguments):
    """The launch file of a package, started with these launch arguments."""
    source = PythonLaunchDescriptionSource(share(package, "launch", launch_file))
    given = {name: str(value) for name, value in arguments.items()}
    return IncludeLaunchDescription(source, launch_arguments=given.items())


def names_file(remaps):
    """A names file of NodeSettings for these (name in the code, name to use) pairs; none: ''."""
    if not remaps:
        return ""
    with tempfile.NamedTemporaryFile(
        "w", prefix="mobility_names_", suffix=".yaml", delete=False
    ) as f:
        yaml.dump({"names": dict(remaps)}, f, Dumper=PlainYaml)
    return f.name


@dataclass(frozen=True)
class Plan:
    """What the arguments decide for one start: the target, its files, names and clock."""

    value: object  # reads a launch argument
    domain: str
    target: Target
    mode: str  # unity: setpoint, effort or twist; the other targets: effort
    sim_time: bool
    overrides: tuple  # the target's settings file, directions (real), extra_params
    remaps: list
    names: str  # file of the renames, '' for none
    sensor_directions: str = ""  # real: the directions file of rover_sensors, for the adapter only
    stepped: object = None  # lockstep: the adapter's file
    synced: object = None  # lockstep: the wheel controller's file

    def on(self, name):
        return self.value(name).lower() in ("true", "1")

    def settings(self, clock=None):
        """The NodeSettings arguments every included launch file takes, but the extra files."""
        sim = self.sim_time if clock is None else clock
        return {"names": self.names, "use_sim_time": flag(sim)}


def clock(value, target, stepped):
    """Whether the stack runs on /clock: the target decides, use_sim_time overrides."""
    sim_time = target.sim_time or stepped is not None
    if value("use_sim_time") != "auto":
        return value("use_sim_time").lower() in ("true", "1")
    return sim_time


def check_files(value, params, sensor_directions):
    """RuntimeError for a file with a block of a node that is gone or that loosens a limit."""
    SettingsFiles.refuse_renamed_nodes(
        value(name) for name in ("extra_params", "actuator_directions", "sensor_directions")
    )
    files = PackageFiles()
    drive_files = [files.node_file(name) for name in NODE_FILES]
    also = [sensor_directions] if sensor_directions else []
    raised = raised_limits(params[0], drive_files + params[1:] + also)
    if raised:
        raise RuntimeError("a settings file may only lower a limit: " + "; ".join(raised))


def make_plan(context, targets):
    """The Plan for the arguments of this start; RuntimeError for a combination that is refused."""

    def value(name):
        return LaunchConfiguration(name).perform(context)

    domain = value("domain")
    target = targets[domain]
    # unity: the wheel loops run in Unity (setpoint), here (effort), or Unity follows cmd_vel
    mode = value("unity_control") if domain == "unity" else "effort"
    if value("control_mode") == "dynamic" and mode != "effort":
        raise RuntimeError(
            "control_mode:=dynamic needs the wheel loops here: unity_control:=effort"
        )
    if value("autotune").lower() in ("true", "1") and (
        mode != "effort" or value("control_mode") == "dynamic"
    ):
        raise RuntimeError(
            "autotune:=true tunes the classic loops here: needs unity_control:=effort and no "
            "control_mode:=dynamic (its observers change the loops it measures)"
        )
    on = value("lockstep").lower() in ("true", "1")
    stepped, synced = lockstep(on, domain, mode, value("link"))
    params = [limits_file(), target.file()]
    sensor_directions = real_files(domain, params, value)
    if value("extra_params"):
        params.append(value("extra_params"))
    check_files(value, params, sensor_directions)
    remaps = remappings(value("names"))
    return Plan(
        value,
        domain,
        target,
        mode,
        clock(value, target, stepped),
        tuple(params[1:]),
        remaps,
        names_file(remaps),
        sensor_directions,
        stepped,
        synced,
    )


def simulation(plan):
    """The simulator or the Unity endpoint, where the target has one and it is asked for."""
    if plan.domain == "gazebo" and plan.on("include_sim"):
        # the stack and the teleop are started here, so the simulator launch starts neither
        arguments = {
            "world": plan.value("world"),
            "gui": plan.value("gui"),
            "drive_stack": "false",
            "teleop": "false",
            "teleop_gui": "false",
        }
        sim = include("rover_bringup", "sim.launch.py", **arguments)
        return [GroupAction(actions=[sim], scoped=True, forwarding=False)]
    if plan.domain == "unity" and plan.on("start_endpoint"):
        return [include("rover_unity", "endpoint.launch.py", ros_ip=plan.value("ros_ip"))]
    return []


def can_system(plan):
    """The CAN system of the real rover, as the three launch files side by side: the drivers,
    managers and supervisor, then the board nodes. The adapter's directions files go to the board
    nodes too, so one file decides which way a motor turns."""
    if not plan.on("can"):
        return []
    if plan.domain != "real":
        raise RuntimeError("can:=true starts the CAN system of the real rover: use domain:=real")
    can = {"channel": plan.value("can_channel")} if plan.value("can_channel") else {}
    actuators = {"actuator_directions": plan.value("actuator_directions")}
    sensors = {"sensor_directions": plan.value("sensor_directions")}
    return [
        include("rover_can", "can.launch.py", **can),
        include(
            "rover_actuators", "actuators.launch.py", **{k: v for k, v in actuators.items() if v}
        ),
        include("rover_sensors", "sensors.launch.py", **{k: v for k, v in sensors.items() if v}),
    ]


def adapter(plan):
    """The target's adapter: its package's launch file, or the real rover's process."""
    if plan.domain == "real":
        can_names = [share("rover_can", "config", "can_topics.yaml")]
        return [real_adapter(can_names + params_of(plan), plan.remaps)]
    target = plan.target
    # unity setpoint and twist: Unity runs the wheel loops or follows cmd_vel, so no effort goes out
    sent = (
        node_file("unity_adapter", {"publish_effort": False})
        if plan.mode != "effort"
        else plan.stepped
    )
    return [
        include(
            target.package,
            target.launch_file,
            **dict(target.launch_arguments),
            params=",".join(plan.overrides[1:]),  # the settings file is the adapter launch's own
            late_params=sent or "",
            **plan.settings(),
        )
    ]


def params_of(plan):
    """The real adapter's parameter entries, a later file winning: the limits, the board health
    pair (one file), the target's file, the directions of rover_actuators
    and of rover_sensors, extra_params, then the clock."""
    target, sent, *extra = plan.overrides
    shared = ConfigFiles().path(BOARD_HEALTH_FILE)
    files = [limits_file(), str(shared), target, sent, plan.sensor_directions, *extra]
    return [*files, {"use_sim_time": plan.sim_time}]


def drive(plan):
    """The drive nodes of rover_drive_control, and model_joints, in one include."""
    # swerve_kinematics owns the steering modes, so it runs in every mode, but for a tuning run:
    # the tuner is then the only publisher of the wheel setpoints
    tuning = plan.on("autotune")
    nodes = ["autotune" if tuning else "swerve_kinematics"]
    late = [node_file("wheel_controller", {"gain_changes": True})] if tuning else []
    if plan.mode != "twist":
        if plan.mode == "setpoint":  # the loops run in Unity: no effort comes here to judge
            late.append(node_file("wheel_controller", {"remote": True}))
            late.append(node_file("mobility_health", {"remote": True}))
        else:
            late.append(plan.synced)
        if plan.value("control_mode") != "file":
            late.append(node_file("wheel_controller", {"control_mode": plan.value("control_mode")}))
        nodes.extend(["wheel_controller", "mobility_health"])
        if plan.on("publish_odom") or (
            plan.value("publish_odom") == "auto" and plan.target.odometry
        ):
            # a running state estimator owns odom -> base_footprint, else the target's file decides
            silent = (
                node_file("wheel_odometry", {"publish_tf": False})
                if plan.on("estimation")
                else None
            )
            late.append(silent)
            nodes.append("wheel_odometry")
    nodes = chosen_drive_nodes(nodes, plan.value("drive_nodes"))
    return [
        include(
            "rover_drive_control",
            "mobility_nodes.launch.py",
            nodes=",".join(nodes),
            model="true",
            params=",".join(plan.overrides),
            late_params=",".join(f for f in late if f),
            **plan.settings(),
        )
    ]


def chosen_drive_nodes(nodes, wanted):
    """The nodes named in `wanted` (commas), in their order; all for an empty one. RuntimeError for
    a name the target does not run."""
    names = [n.strip() for n in wanted.split(",") if n.strip()]
    if not names:
        return nodes
    unknown = [n for n in names if n not in nodes]
    if unknown:
        raise RuntimeError(f"drive_nodes: {', '.join(unknown)} is not one of {', '.join(nodes)}")
    return [n for n in nodes if n in names]


def safety(plan):
    """The brake owner, on every target, with or without a teleop, on wall time: the hold-off is
    a person's timing."""
    return include(
        "rover_safety", "safety.launch.py", params=",".join(plan.overrides), **plan.settings(False)
    )


def teleop(plan):
    """The operator input nodes, on wall time in every domain; none for input:=none."""
    kind = plan.value("input")
    if kind == "none":
        return []
    return [
        include(
            "rover_teleop",
            "teleop.launch.py",
            input=kind,
            keyboard_prefix=plan.value("keyboard_prefix"),
            params=",".join(plan.overrides),
            **plan.settings(False),
        )
    ]


def arm(plan):
    """The arm controls with arm:=true, on wall time: the arm is not simulated, and its ramps and
    timeouts are a person's timing."""
    if not plan.on("arm"):
        return []
    return [
        include(
            "rover_arm_control",
            "arm_nodes.launch.py",
            params=",".join(plan.overrides),
            **plan.settings(False),
        )
    ]


def model(plan):
    """robot_state_publisher; gazebo has it from sim.launch.py with the simulator's own model."""
    if plan.domain == "gazebo":
        return []
    return [include("rover_description", "description.launch.py", **plan.settings())]


def setup(context, targets=DOMAINS):
    plan = make_plan(context, targets)
    estimate = estimation(plan.on("estimation"), plan.domain, plan.sim_time, plan.remaps)
    return [
        *simulation(plan),
        *can_system(plan),
        *estimate,
        mux(plan.remaps),
        *model(plan),
        *adapter(plan),
        safety(plan),
        *drive(plan),
        *teleop(plan),
        *arm(plan),
    ]


def mux(remaps):
    """twist_mux, the one publisher of cmd_vel. On wall time, as the people and the teleop are."""
    renamed = dict(remaps).get("cmd_vel", "cmd_vel")
    return Node(
        package="twist_mux",
        executable="twist_mux",
        name="twist_mux",
        output="screen",
        parameters=[str(ConfigFiles().path("mobility/mux.yaml")), {"use_sim_time": False}],
        remappings=[("cmd_vel_out", renamed), *remaps],
        respawn=True,
        respawn_delay=MUX_RESPAWN_DELAY,
    )


def real_adapter(params, remaps):
    """The real adapter: drive_actuator and drive_sensor in one process (drive_adapter). The files
    hold a block for each node. No name here: it would rename both nodes."""
    return Node(
        package="rover_bringup",  # the process that joins the two packages
        executable="drive_adapter",
        output="screen",
        parameters=params,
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
