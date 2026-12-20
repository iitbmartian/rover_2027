"""The Gazebo adapter of the drive stack: efforts in, the simulator's joints out.

ros2 run rover_gazebo gazebo_adapter.py, with config/gazebo_drive.yaml.

The efforts (mobility/effort_cmd) become duties, go through the DC motor model to a torque on
steer_pid_controller/commands and wheel_pid_controller/commands, and the simulator's joint states
come back as mobility/joint_states and mobility/joint_health, at update_rate. With back_emf_in_physics
the torque sent is the one of the duty alone, and the back-EMF is the damping of the joint in the
robot model: the physics applies it without delay, as a real motor does. Joint names and signs come
from the rover geometry. The simulator launch spawns those effort controllers active;
switch_controllers:=true makes the adapter activate them itself and hold zero torque until then.
"""

from rclpy.qos import qos_profile_sensor_data
from rover_drive_adapter_kit.simulator.simulator_adapter import SimulatorAdapter
from rover_drive_joints.joint_names import JOINTS
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader
from rover_motor_model.motor_parameters import MotorParameters
from rover_motor_model.motor_settings import DRIVE_MOTOR, STEER_MOTOR
from rover_node_kit.node.parameters import NodeParameters
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.values.wheels import WHEELS, WheelOrder
from std_msgs.msg import Float64MultiArray

from rover_gazebo.drive.controller_switch import ControllerSwitch
from rover_gazebo.drive.joint_torques import JointTorques
from rover_gazebo.drive.suspension_relay import SuspensionRelay


class GazeboDriveNode(SimulatorAdapter):
    """The node `gazebo_adapter`. Zero torque until the controllers are active, and on exit.

    NodeProcess.run(GazeboDriveNode, on_exit=GazeboDriveNode.stop_joints)
    """

    SETTINGS_FILE = "config/gazebo_drive.yaml of rover_gazebo"
    PUBLISH_ON_INGEST = False  # the simulator reports at the physics rate: joints at update_rate

    def __init__(self, **node_kwargs):
        geometry = GeometryLoader.load(GeometryLoader.default_path())
        super().__init__(
            "gazebo_adapter",
            joint_defaults=JointTorques.joint_defaults(geometry),
            **node_kwargs,
        )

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

    def on_effort(self, msg):
        """Apply a new effort at once."""
        super().on_effort(msg)
        self.apply()  # waiting for the next tick would be delay inside the wheel loops

    def ingest(self, topic, msg):
        """Take the simulator's joints, the suspension among them."""
        super().ingest(topic, msg)
        self.suspension.take(msg)

    def step(self):
        """One tick: publish the joints and command the torques."""
        self.publish_feedback()
        self.suspension.publish()
        self.apply()

    def apply(self):
        """Command the joint torques of the latest duties at the current joint speeds."""
        duties = self.duties() if self.switch.active else dict.fromkeys(JOINTS, 0.0)
        self._command(*self.torques.of(duties, self.vel))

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
