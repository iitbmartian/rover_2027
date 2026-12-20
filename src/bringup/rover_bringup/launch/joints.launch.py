"""Start the model and the joints of one domain: the real rover, the Gazebo simulator or Unity.

ros2 launch rover_bringup joints.launch.py domain:=hardware
ros2 launch rover_bringup joints.launch.py domain:=gazebo model_joint_states:=gz/joint_states
ros2 launch rover_bringup joints.launch.py domain:=unity
ros2 launch rover_bringup joints.launch.py domain:=unity unity_control:=effort lockstep:=true \\
    link:=rover

This is the one part of the stack that depends on the domain; mobility.launch.py does not. You
rarely start it yourself: hardware.launch.py includes it with domain:=hardware, sim.launch.py with
the simulator it starts. It starts

    robot_state_publisher  rover_description description.launch.py, the model
    the joints             hardware: wheel_joints (rover_joints joints.launch.py)
                           gazebo:   gazebo_adapter (rover_gazebo adapter.launch.py)
                           unity:    unity_adapter (rover_unity adapter.launch.py)

and they answer the controls: mobility/joint_states and mobility/joint_health out, and
mobility/effort_cmd in. The clock follows the domain: use_sim_time:=auto is true for gazebo, and
for unity with lockstep, where the model is on /clock and the adapter, which makes /clock, stays
on wall time.

The modes of Unity, with the file of the same mode for mobility.launch.py (configs/mobility/
parameters), are unity_control:=setpoint (Unity runs the wheel loops, the default; unity.yaml),
effort (they run here, and lockstep:=true lets Unity step only when answered; unity_effort.yaml and
unity_lockstep.yaml) and twist (Unity follows cmd_vel, with mobility.launch.py
drive_nodes:=swerve_kinematics). `link` is the rover link to emulate in lockstep, rover_unity
config/links/<name>.yaml. `params` are more parameter files of the joint node, after its own;
`names` is a file renaming topics, as configs/mobility/names.yaml does.
"""

import os
import tempfile
from dataclasses import dataclass

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from rover_configs import PlainYaml
from rover_node_kit.launch.node_settings import NodeSettings
from rover_node_kit.launch.settings_files import SettingsFiles

UNITY_MODES = ["setpoint", "effort", "twist"]
FLAGS = ["true", "false"]


@dataclass(frozen=True)
class Domain:
    """What differs between the domains: the launch file of the joints and the clock.

    Domain("rover_gazebo", "adapter.launch.py", sim_time=True)
    """

    package: str
    launch_file: str
    sim_time: bool = False  # whether use_sim_time:=auto is true


DOMAINS = {
    "hardware": Domain("rover_joints", "joints.launch.py"),
    "gazebo": Domain("rover_gazebo", "adapter.launch.py", sim_time=True),
    "unity": Domain("rover_unity", "adapter.launch.py"),
}


def share(package, *parts):
    return os.path.join(get_package_share_directory(package), *parts)


def node_file(node, values):
    """A parameter file for one node. A node's own block of a file beats a "/**" block and -p."""
    with tempfile.NamedTemporaryFile("w", prefix="joints_", suffix=".yaml", delete=False) as f:
        yaml.dump({node: {"ros__parameters": values}}, f, Dumper=PlainYaml)
    return f.name


def include(package, launch_file, **arguments):
    """The launch file of a package, started with these launch arguments, also the empty ones: an
    include does not scope them, so a value of this file would reach it otherwise."""
    source = PythonLaunchDescriptionSource(share(package, "launch", launch_file))
    given = {name: str(value) for name, value in arguments.items()}
    return IncludeLaunchDescription(source, launch_arguments=given.items())


@dataclass(frozen=True)
class Plan:
    """What the arguments decide for one start. Plan.read(context) checks them.

    Plan.read(context).adapter()
    """

    domain: str
    params: str  # the joint node's extra files, commas
    names: str
    sim_time: bool  # the model's clock
    mode: str  # unity: setpoint, effort or twist; the other domains: effort
    lockstep: bool
    link: str
    model_arguments: str
    joint_states: str

    @classmethod
    def read(cls, context):
        """The Plan of the arguments in `context`; RuntimeError for a refused combination."""

        def value(name):
            return LaunchConfiguration(name).perform(context)

        domain = value("domain")
        mode = value("unity_control") if domain == "unity" else "effort"
        plan = cls(
            domain,
            value("params"),
            value("names"),
            cls._clock(value("use_sim_time"), domain, value("lockstep") == "true", mode),
            mode,
            value("lockstep") == "true",
            value("link"),
            value("model_arguments"),
            value("model_joint_states"),
        )
        plan.check()
        return plan

    @staticmethod
    def _clock(wanted, domain, lockstep, mode):
        """Whether the model runs on /clock: the domain decides, use_sim_time overrides."""
        if wanted != "auto":
            return wanted == "true"
        return DOMAINS[domain].sim_time or (lockstep and mode == "effort")

    def check(self):
        """RuntimeError for a lockstep that is not Unity's, a link without lockstep or a file with a
        block of a node that is gone."""
        if not self.lockstep and self.link:
            raise RuntimeError("link:= needs lockstep:=true")
        if self.lockstep and (self.domain != "unity" or self.mode != "effort"):
            raise RuntimeError("lockstep:=true is for domain:=unity unity_control:=effort")
        SettingsFiles.refuse_renamed_nodes(NodeSettings.split(self.params))
        NodeSettings.refuse_unknown_names(self.names)

    def settings(self):
        """The NodeSettings arguments every included launch file takes, but the late files."""
        return {
            "params": self.params,
            "names": self.names,
            "use_sim_time": "true" if self.sim_time else "false",
        }

    def late_params(self):
        """The file written for the Unity adapter that has to win, '' for none. It runs on wall
        time itself in lockstep, since it makes /clock."""
        if self.domain != "unity":
            return ""
        if self.mode != "effort":
            # Unity runs the wheel loops or follows cmd_vel, so no effort goes out
            return node_file("unity_adapter", {"publish_effort": False})
        if not self.lockstep:
            return ""
        values = {**self._link(), "lockstep": True, "use_sim_time": False}
        return node_file("unity_adapter", values)

    def _link(self):
        if not self.link:
            return {}
        path = share("rover_unity", "config", "links", f"{self.link}.yaml")
        if not os.path.exists(path):
            raise RuntimeError(f"link:={self.link}: no such file {path}")
        with open(path) as f:
            return yaml.safe_load(f)["unity_adapter"]["ros__parameters"]


class JointsLaunch:
    """The model and the joints of a domain.

    Example:
        ros2 launch rover_bringup joints.launch.py domain:=unity
    """

    def description(self):
        """Declare the arguments, then start the model and the joints."""
        return LaunchDescription([*self._arguments(), OpaqueFunction(function=self.setup)])

    @staticmethod
    def _arguments():
        texts = [  # name, default, choices, description
            ("domain", None, list(DOMAINS), "what answers the controls"),
            ("params", "", None, "parameter files of the joint node, commas, after its own"),
            ("names", "", None, "a file renaming some topics of configs/mobility/names.yaml"),
            ("use_sim_time", "auto", ["auto", *FLAGS], "auto: true for gazebo and for lockstep"),
            ("unity_control", "setpoint", UNITY_MODES, "unity: who runs the wheel loops"),
            ("lockstep", "false", FLAGS, "unity effort mode: Unity steps only when answered"),
            ("link", "", None, "lockstep: the rover link, rover_unity config/links/<name>.yaml"),
            (
                "model_arguments",
                "",
                None,
                "xacro arguments of the model, name:=value with blanks; empty: those of "
                "rover_description description.launch.py",
            ),
            (
                "model_joint_states",
                "",
                None,
                "topic the model's joint states come from; empty: mobility/joint_states",
            ),
        ]
        return [
            DeclareLaunchArgument(name, default_value=value, choices=choices, description=text)
            for name, value, choices, text in texts
        ]

    def setup(self, context):
        """The model, then the joints, for the arguments in `context`."""
        plan = Plan.read(context)
        return [self._model(plan), self._joints(plan)]

    @staticmethod
    def _model(plan):
        return include(
            "rover_description",
            "description.launch.py",
            names=plan.names,
            use_sim_time=plan.settings()["use_sim_time"],
            model_arguments=plan.model_arguments,
            joint_states=plan.joint_states,
        )

    @staticmethod
    def _joints(plan):
        domain = DOMAINS[plan.domain]
        return include(
            domain.package, domain.launch_file, late_params=plan.late_params(), **plan.settings()
        )


def generate_launch_description():
    """Entry point of ros2 launch."""
    return JointsLaunch().description()
