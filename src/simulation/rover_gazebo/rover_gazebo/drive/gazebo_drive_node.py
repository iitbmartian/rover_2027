"""The Gazebo adapter of the drive stack: joint states to feedback, efforts to joint torques.

ros2 run rover_gazebo gazebo_adapter.py, with config/gazebo_drive.yaml.

u goes through the DC motor model to a torque on steer_pid_controller/commands and
wheel_pid_controller/commands. With back_emf_in_physics the torque sent is the one of the duty
alone, and the back-EMF is the damping of the joint in the robot model: the physics applies it
without delay, as a real motor does. Joint names and signs come from the rover geometry, the
file of the parameter kinematics_file. The
simulator launch spawns those effort controllers active; switch_controllers:=true makes the adapter
activate them itself and hold zero torque until then.
"""

from rclpy.qos import qos_profile_sensor_data
from rover_drive_adapter_kit.adapter_node import AdapterNode
from rover_drive_joints.joint_names import JOINTS
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader
from rover_motor_model.motor_parameters import MotorParameters
from rover_motor_model.motor_settings import DRIVE_MOTOR, STEER_MOTOR
from rover_msgs.msg import WheelFeedback
from rover_node_kit.node.parameters import NodeParameters
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.values.wheels import WHEELS, WheelOrder
from std_msgs.msg import Float64MultiArray

from rover_gazebo.drive.controller_switch import ControllerSwitch
from rover_gazebo.drive.joint_torques import JointTorques
from rover_gazebo.drive.suspension_relay import SuspensionRelay


class GazeboDriveNode(AdapterNode):
    """The node `gazebo_adapter`. Zero torque until the controllers are active, and on exit.

    NodeProcess.run(GazeboDriveNode, on_exit=GazeboDriveNode.stop_joints)
    """

    SOURCE = WheelFeedback.SOURCE_GAZEBO
    SETTINGS_FILE = "config/gazebo_drive.yaml of rover_gazebo"

    def __init__(self, **node_kwargs):
        super().__init__("gazebo_adapter", joint_defaults=self._geometry_joints, **node_kwargs)

        def p(name, default):
            return NodeParameters.read(self, name, default)

        self.steer_motor = MotorParameters.motor(self, "steer_motor", STEER_MOTOR)
        self.drive_motor = MotorParameters.motor(self, "drive_motor", DRIVE_MOTOR)
        back_emf_in_physics = bool(p("back_emf_in_physics", True))
        self.order = WheelOrder.check(p("command_order", list(WHEELS)), "command_order")
        self.torques = JointTorques(
            self.order, self.steer_motor, self.drive_motor, self.maps, back_emf_in_physics
        )
        self.steer_pub = self.create_publisher(
            Float64MultiArray, p("steer_command_topic", "steer_pid_controller/commands"), 10
        )
        self.drive_pub = self.create_publisher(
            Float64MultiArray, p("drive_command_topic", "wheel_pid_controller/commands"), 10
        )
        self.suspension = SuspensionRelay(
            self,
            p("suspension_joints", ["FLS_joint", "FRS_joint", "BLS_joint", "BRS_joint"]),
        )
        self.start_joint_state_ingest(qos=qos_profile_sensor_data)

        self.switch = ControllerSwitch(
            self,
            p("switch_controllers", False),
            p("activate_controllers", ["steer_pid_controller", "wheel_pid_controller"]),
            p("switch_service", "controller_manager/switch_controller"),
        )
        self.create_timer(1.0 / self.rate, self.step)

    @staticmethod
    def _geometry_joints(node):
        """Joint names and signs of the rover in kinematics_file, empty for the old rover."""
        path = NodeParameters.read(node, "kinematics_file", "") or GeometryLoader.default_path()
        return JointTorques.joint_defaults(GeometryLoader.load(path))

    def on_effort(self, msg):
        """Apply a new effort at once."""
        super().on_effort(msg)
        self.apply()  # waiting for the next tick would be delay inside the wheel loops

    def ingest(self, topic, msg):
        """Take the simulator's joints, the suspension among them."""
        super().ingest(topic, msg)
        self.suspension.take(msg)

    def step(self):
        """One tick: publish the feedback and command the torques."""
        self.publish_feedback()
        self.suspension.publish()
        self.apply()

    def apply(self):
        """Command the joint torques of the latest effort at the current joint speeds."""
        effort = self.current_effort() if self.switch.active else dict.fromkeys(JOINTS, 0.0)
        u = {joint: self.duty(joint, value) for joint, value in effort.items()}
        self.applied = dict(u)
        self._command(*self.torques.of(u, self.vel))

    def stop_joints(self):
        """Command zero torque on every joint."""
        zeros = [0.0] * len(self.order)
        self._command(zeros, zeros)

    def _command(self, steer, drive):
        self.steer_pub.publish(Float64MultiArray(data=steer))
        self.drive_pub.publish(Float64MultiArray(data=drive))


def main():
    """ros2 run rover_gazebo gazebo_adapter.py"""
    NodeProcess.run(GazeboDriveNode, on_exit=GazeboDriveNode.stop_joints)
