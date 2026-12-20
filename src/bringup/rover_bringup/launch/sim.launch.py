"""Start a simulator and the rover's joints in it: Gazebo or Unity.

ros2 launch rover_bringup sim.launch.py world:=flat.sdf gui:=false
ros2 launch rover_bringup sim.launch.py sim:=unity unity_control:=effort lockstep:=true link:=rover

Gazebo: rover_gazebo gazebo.launch.py (the world, the spawn, the bridge and the controllers), then
joints.launch.py domain:=gazebo, with the model's xacro arguments of rover_gazebo and the
simulator's joint states. Unity: rover_unity endpoint.launch.py, then joints.launch.py
domain:=unity.

The drive stack and the brake are not started here: mobility.launch.py parameters:=gazebo (or
unity) and rover_teleop teleop.launch.py, each in a terminal of its own. Navigation parts, such as
ekf.launch.py, follow the same way.
"""

from dataclasses import dataclass

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from rover_gazebo.launching.gazebo_model import GazeboModel

FLAG = ["true", "false", "True", "False", "1", "0"]
SIMS = ["gazebo", "unity"]
ARGUMENTS = [  # name, default, choices, description
    ("sim", "gazebo", SIMS, "the simulator"),
    ("world", "empty_world.sdf", None, "gazebo: a file in rover_gazebo/worlds/"),
    ("gz_version", "harmonic", ["harmonic", "fortress"], "gazebo: picks the plugin names"),
    ("physics_engine", "", None, "gazebo: gz sim --physics-engine, empty keeps DART"),
    ("mass_scale", "1.0", None, "gazebo: scales every body mass"),
    ("mesh_collision", "false", None, "gazebo: mesh collision on chassis, rockers and knuckles"),
    ("gui", "true", FLAG, "gazebo: false runs it without a window"),
    ("x", "0.0", None, "gazebo: spawn position"),
    ("y", "0.0", None, "gazebo: spawn position"),
    ("z", "0.02", None, "gazebo: spawn position"),
    ("yaw", "0.0", None, "gazebo: spawn heading"),
    ("ros_ip", "127.0.0.1", None, "unity: bind address of the endpoint"),
    ("port", "10000", None, "unity: TCP port of the endpoint"),
    ("unity_control", "setpoint", ["setpoint", "effort", "twist"], "unity: who closes the loops"),
    ("lockstep", "false", FLAG, "unity: step the simulation with the controls"),
    ("link", "", None, "unity: file of the link settings, as joints.launch.py reads it"),
    ("names", "", None, "a file renaming some topics of configs/mobility/names.yaml"),
]
UNITY_ONLY = ("unity_control", "lockstep", "link")


@dataclass(frozen=True)
class Include:
    """One launch file of a package, with the values it is given.

    An include does not scope launch arguments, so the include sits in a group that forwards none:
    gz_version here is a name, and the launch file of ros_gz_sim has a gz_version that is a number.
    """

    package: str
    launch_file: str
    arguments: dict

    def action(self):
        """The scoped group with the include."""
        source = PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare(self.package), "launch", self.launch_file])
        )
        include = IncludeLaunchDescription(source, launch_arguments=self.arguments.items())
        return GroupAction(scoped=True, forwarding=False, actions=[include])


class SimLaunch:
    """The launch description of the chosen simulator and the rover's joints."""

    def description(self):
        """The arguments, then what the chosen simulator needs."""
        arguments = [
            DeclareLaunchArgument(name, default_value=default, choices=choices, description=text)
            for name, default, choices, text in ARGUMENTS
        ]
        return LaunchDescription([*arguments, OpaqueFunction(function=self._start)])

    def _start(self, context):
        def value(name):
            return LaunchConfiguration(name).perform(context)

        if value("sim") == "gazebo":
            return self._gazebo(value)
        return self._unity(value)

    def _gazebo(self, value):
        gazebo = {
            name: value(name) for name in ("world", "physics_engine", "gui", "x", "y", "z", "yaw")
        }
        model = GazeboModel.read().arguments(
            value("gz_version"), value("mass_scale"), value("mesh_collision")
        )
        simulator = Include("rover_gazebo", "gazebo.launch.py", gazebo).action()
        return [simulator, self._joints(value, model, "gz/joint_states")]

    def _unity(self, value):
        endpoint = {"ros_ip": value("ros_ip"), "port": value("port")}
        simulator = Include("rover_unity", "endpoint.launch.py", endpoint).action()
        return [simulator, self._joints(value, "", "")]

    @staticmethod
    def _joints(value, model_arguments, model_joint_states):
        """joints.launch.py of this domain. params and use_sim_time are the domain's own."""
        arguments = {
            "domain": value("sim"),
            "params": "",
            "names": value("names"),
            "use_sim_time": "auto",
            "model_arguments": model_arguments,
            "model_joint_states": model_joint_states,
            **{name: value(name) for name in UNITY_ONLY},
        }
        return Include("rover_bringup", "joints.launch.py", arguments).action()


def generate_launch_description():
    """Entry point of ros2 launch."""
    return SimLaunch().description()
