"""Start the drive stack on a fake Unity: the joints of Unity and the controls, no simulator.

ros2 launch rover_fakes unity.launch.py                           # Unity runs the wheel loops
ros2 launch rover_fakes unity.launch.py unity_control:=effort     # the loops run here
ros2 launch rover_fakes unity.launch.py unity_control:=effort lockstep:=true link:=rover
ros2 launch rover_fakes unity.launch.py unity_control:=twist      # Unity follows cmd_vel

It is what a person types for Unity, in one launch, so that a test has the stack in one place:
rover_bringup joints.launch.py domain:=unity (the model and unity_adapter) and mobility.launch.py
parameters:=unity, with the file of the mode in extra_params (configs/mobility/parameters:
unity_effort.yaml, unity_lockstep.yaml) and the clock of the lockstep. The ROS-TCP endpoint is not
started: a test process, tests/support/fakes/fake_unity.py, publishes what Unity would. No brake or
teleop runs here; publish_tf:=false leaves odom -> base_footprint to a state estimator.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from rover_configs import ConfigFiles
from rover_fakes.launching.controls_stack import ControlsStack

MODES = ["setpoint", "effort", "twist"]
FLAGS = ["true", "false"]


class UnityStack:
    """The joints of Unity and the controls for one mode.

    UnityStack().description()
    """

    def description(self):
        """The arguments, then the two launch files."""
        texts = [  # name, default, choices, description
            ("unity_control", "setpoint", MODES, "who runs the wheel loops, as joints.launch.py"),
            ("lockstep", "false", FLAGS, "effort mode: Unity steps only when answered"),
            ("link", "", None, "lockstep: the rover link to emulate"),
            ("publish_tf", "auto", ["auto", "false"], "as mobility.launch.py"),
        ]
        arguments = [
            DeclareLaunchArgument(name, default_value=value, choices=choices, description=text)
            for name, value, choices, text in texts
        ]
        return LaunchDescription([*arguments, OpaqueFunction(function=self.setup)])

    def setup(self, context):
        """joints.launch.py, then mobility.launch.py, both with the mode."""
        mode, lockstep = self.value(context, "unity_control"), self.value(context, "lockstep")
        include = ControlsStack.include
        return [
            include(
                "rover_bringup",
                "joints.launch.py",
                domain="unity",
                params="",
                names="",
                use_sim_time="auto",
                unity_control=mode,
                lockstep=lockstep,
                link=self.value(context, "link"),
                model_arguments="",
                model_joint_states="",
            ),
            include(
                "rover_bringup",
                "mobility.launch.py",
                parameters="unity",
                publish_odom="true",
                publish_tf=self.value(context, "publish_tf"),
                use_sim_time="true" if lockstep == "true" else "auto",
                extra_params=self.mode_file(mode, lockstep == "true"),
                names="",
                drive_nodes="swerve_kinematics" if mode == "twist" else "",
            ),
        ]

    @staticmethod
    def mode_file(mode, lockstep):
        """The parameters file of the mode for the controls, '' for Unity running the loops."""
        name = "unity_lockstep" if lockstep else "unity_effort" if mode == "effort" else ""
        return str(ConfigFiles().path(f"mobility/parameters/{name}.yaml")) if name else ""

    @staticmethod
    def value(context, name):
        return ControlsStack.value(context, name)


def generate_launch_description():
    return UnityStack().description()
