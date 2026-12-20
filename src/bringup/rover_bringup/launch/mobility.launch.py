"""Start the mobility controls: twist_mux, swerve_kinematics, wheel_controller and wheel_odometry.

ros2 launch rover_bringup mobility.launch.py                        # the real rover
ros2 launch rover_bringup mobility.launch.py parameters:=gazebo
ros2 launch rover_bringup mobility.launch.py parameters:=unity
ros2 launch rover_bringup mobility.launch.py parameters:=unity use_sim_time:=true \\
    extra_params:=<repo>/configs/mobility/parameters/unity_lockstep.yaml

They are the same four nodes on the real rover, in Gazebo and in Unity: the controls take
mobility/joint_states and give mobility/effort_cmd, and what answers them differs. That is
joints.launch.py, which hardware.launch.py (wheel_joints) and sim.launch.py (the simulator's
adapter) start with their domain. This launch has no domain. What differs here are the values:
`parameters:=` names the file configs/mobility/parameters/<name>.yaml (hardware, gazebo, unity)
with the gains and the odometry settings of that target.

twist_mux takes cmd_vel_teleop and cmd_vel_nav into cmd_vel (configs/mobility/mux.yaml).
The nodes of rover_drive_control load, in this order: configs/mobility/limits.yaml, the node's own
file in configs/mobility/nodes, the parameters file, extra_params, the clock (use_sim_time), then
the file this launch writes for publish_tf:=false. The drive nodes use placeholder names, mapped by
rover_drive_control config/names.yaml; configs/mobility/names.yaml renames the exact names, in
every launch file that takes NodeSettings.

**The brake is in teleop.launch.py.** Without it the drive counts the brake as released and moves
on the first command, with no way to brake: start teleop.launch.py first, with input:=none when
nobody drives by hand. The other parts have launch files of their own, started beside this one:
hardware.launch.py (the CAN buses, the board nodes, the Bench, wheel_joints and the model),
sim.launch.py (the simulator, its joints and the model), rover_teleop teleop.launch.py,
rover_arm_control arm_nodes.launch.py and rover_ekf ekf.launch.py (the position filter, with
publish_tf:=false here). The mock target has its own launch, rover_fakes mock.launch.py.
"""

import tempfile
from dataclasses import dataclass
from functools import partial

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rover_configs import ConfigFiles, PlainYaml
from rover_drive_control.settings import NODE_FILES, PACKAGE, PackageFiles
from rover_node_kit.launch.node_settings import NodeSettings
from rover_node_kit.launch.restartable_node import RestartableNode
from rover_node_kit.launch.settings_files import SettingsFiles

MUX_RESPAWN_DELAY = 1.0  # s
OPTIONS = ("hardware", "gazebo", "unity")  # configs/mobility/parameters/<name>.yaml
SIM_CLOCK = ("gazebo",)  # the parameters files of the targets that run on /clock
FLAGS = ["true", "false"]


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


def node_file(node, values):
    """A parameter file for one node. A node's own block of a file beats a "/**" block and -p."""
    with tempfile.NamedTemporaryFile("w", prefix="mobility_", suffix=".yaml", delete=False) as f:
        yaml.dump({node: {"ros__parameters": values}}, f, Dumper=PlainYaml)
    return f.name


@dataclass(frozen=True)
class Plan:
    """What the arguments decide for one start: the files, names, clock and nodes.

    Plan(("hardware.yaml",), (), False, ("wheel_controller",), "")
    """

    params: tuple  # the parameters file, then extra_params
    renames: tuple  # of (name in the code, name to use)
    sim_time: bool
    nodes: tuple  # the drive nodes to start
    silent: str  # file that stops the odometry's transform, "" for none

    def settings(self, name):
        """The NodeSettings of one drive node: the file written for it loads last."""
        late = (self.silent,) if self.silent and name == "wheel_odometry" else ()
        return NodeSettings(self.params, late, self.renames, self.sim_time)


class MobilityLaunch:
    """The mobility controls with the parameters file the arguments name.

    options: the names the `parameters` argument takes. find(name): the path of the file of a name,
    the file of configs/mobility/parameters for none.

    Example:
        launch = MobilityLaunch()
        LaunchDescription([*launch.arguments(), OpaqueFunction(function=launch.setup)])
    """

    def __init__(self, options=OPTIONS, default="hardware", find=None):
        self._options = tuple(options)
        self._default = default
        self._find = find or self._configs_file

    @staticmethod
    def _configs_file(name):
        return str(ConfigFiles().path(f"mobility/parameters/{name}.yaml"))

    def settings_file(self, name):
        """Path of the parameters file of an option, as a string."""
        return self._find(name)

    def arguments(self):
        """The launch arguments."""
        texts = [  # name, default, choices, description
            ("parameters", self._default, list(self._options), self._parameters_text()),
            ("publish_odom", "true", FLAGS, "wheel odometry on mobility/wheel_odom"),
            (
                "publish_tf",
                "auto",
                ["auto", "false"],
                "false: wheel_odometry leaves odom -> base_footprint to a state estimator; auto is "
                "what the parameters file says",
            ),
            ("use_sim_time", "auto", ["auto", *FLAGS], "auto is true for parameters:=gazebo only"),
            (
                "extra_params",
                "",
                None,
                "one more parameter file, loaded after the parameters file; the clock and the "
                "file for publish_tf:=false follow it",
            ),
            ("names", "", None, "a file renaming some topics of configs/mobility/names.yaml"),
            (
                "drive_nodes",
                "",
                None,
                "the drive nodes to start, commas, empty: all. wheel_controller alone runs the "
                "loops on setpoints sent by another program, with no swerve_kinematics; "
                "swerve_kinematics alone is for Unity following cmd_vel",
            ),
        ]
        return [
            DeclareLaunchArgument(name, default_value=value, choices=choices, description=text)
            for name, value, choices, text in texts
        ]

    def _parameters_text(self):
        files = ", ".join(self._options)
        return f"the values of the target, from configs/mobility/parameters/<name>.yaml: {files}"

    def description(self):
        """The arguments, then the nodes."""
        return LaunchDescription([*self.arguments(), OpaqueFunction(function=self.setup)])

    def setup(self, context):
        """twist_mux and the drive nodes for the arguments in `context`; RuntimeError for a
        combination that is refused."""
        plan = self.plan(context)
        nodes = (
            action
            for name in plan.nodes
            for action in RestartableNode.actions(partial(self._drive_node, plan, name))
        )
        return [self._mux(plan.renames), *nodes]

    def plan(self, context):
        """The Plan of this start, with the files checked."""

        def value(name):
            return LaunchConfiguration(name).perform(context)

        params = [self.settings_file(value("parameters"))]
        if value("extra_params"):
            params.append(value("extra_params"))
        self._check_files(params, value("extra_params"), value("names"))
        clock = value("use_sim_time")
        sim_time = value("parameters") in SIM_CLOCK if clock == "auto" else clock == "true"
        odometry = value("publish_odom") == "true"
        silent = value("publish_tf") == "false" and odometry
        started = ["swerve_kinematics", "wheel_controller"]
        if odometry:
            started.append("wheel_odometry")
        return Plan(
            tuple(params),
            tuple(NodeSettings.all_renames(value("names"))),
            sim_time,
            tuple(self._chosen(started, value("drive_nodes"))),
            node_file("wheel_odometry", {"publish_tf": False}) if silent else "",
        )

    @staticmethod
    def _check_files(params, extra, names):
        """RuntimeError for a file with a block of a node that is gone or that loosens a limit, and
        for a names file with a name the code does not have."""
        NodeSettings.refuse_unknown_names(names)
        SettingsFiles.refuse_renamed_nodes([extra])
        files = PackageFiles()
        drive_files = [files.node_file(name) for name in NODE_FILES]
        raised = raised_limits(limits_file(), drive_files + params)
        if raised:
            raise RuntimeError("a settings file may only lower a limit: " + "; ".join(raised))

    @staticmethod
    def _chosen(started, wanted):
        """The nodes named in `wanted` (commas), in their order; all for an empty one.
        RuntimeError for a name that is not started."""
        names = NodeSettings.split(wanted)
        unknown = [n for n in names if n not in started]
        if unknown:
            raise RuntimeError(
                f"drive_nodes: {', '.join(unknown)} is not one of {', '.join(started)}"
            )
        return [n for n in started if n in names] if names else started

    @staticmethod
    def _drive_node(plan, name):
        """One node of rover_drive_control, with the files of the plan."""
        files = PackageFiles()
        settings = plan.settings(name)
        return Node(
            package=PACKAGE,
            executable=name,
            name=name,
            output="screen",
            parameters=settings.parameters(files.parameters(name)),
            remappings=files.remappings(name, settings.renames) + list(settings.renames),
        )

    @staticmethod
    def _mux(renames):
        """twist_mux, the one publisher of cmd_vel. On wall time, as the people and the teleop
        are."""
        renamed = dict(renames).get("cmd_vel", "cmd_vel")
        return Node(
            package="twist_mux",
            executable="twist_mux",
            name="twist_mux",
            output="screen",
            parameters=[str(ConfigFiles().path("mobility/mux.yaml")), {"use_sim_time": False}],
            remappings=[("cmd_vel_out", renamed), *renames],
            respawn=True,
            respawn_delay=MUX_RESPAWN_DELAY,
        )


def generate_launch_description():
    """Entry point of ros2 launch."""
    return MobilityLaunch().description()
