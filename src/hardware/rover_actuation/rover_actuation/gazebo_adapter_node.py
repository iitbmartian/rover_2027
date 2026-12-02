"""The simulator adapter of the drive stack: joint states to feedback, efforts to joint torques.

u goes through the DC motor model to a torque on steer_pid_controller/commands and
wheel_pid_controller/commands. With back_emf_in_physics the torque sent is the one of the duty
alone, and the back-EMF is the damping of the joint in the robot model: the physics applies it
without delay, as a real motor does. Joint names and signs come from the rover geometry. The
simulator launch spawns those effort controllers active; switch_controllers:=true makes the adapter
activate them itself and hold zero torque until then.
"""

from controller_manager_msgs.srv import SwitchController
from rclpy.qos import qos_profile_sensor_data
from rover_kinematics.geometry import default_path, load_geometry
from rover_msgs.msg import WheelFeedback
from rover_ros_utils.params import param
from rover_ros_utils.runner import run_node
from rover_ros_utils.topics import JOINTS, WHEELS
from std_msgs.msg import Float64MultiArray

from rover_actuation.adapter import AdapterNode
from rover_actuation.motor import DRIVE_MOTOR, STEER_MOTOR, motor_params, motor_torque


def joint_defaults(geometry):
    """Simulator name and sign of every joint, from the rover geometry."""
    out = {}
    for wheel, station in zip(WHEELS, geometry.stations, strict=True):
        out[f"{wheel}_steer"] = {"name": station.steer_joint, "sign": station.steer_sign}
        out[f"{wheel}_drive"] = {"name": station.drive_joint, "sign": station.drive_sign}
    return out


class GazeboAdapterNode(AdapterNode):
    SOURCE = WheelFeedback.SOURCE_GAZEBO

    def __init__(self, **node_kwargs):
        geometry = load_geometry(default_path())
        super().__init__(
            "gazebo_adapter",
            default_rate=100.0,
            joint_defaults=joint_defaults(geometry),
            **node_kwargs,
        )

        def p(name, default):
            return param(self, name, default)

        self.steer_motor = motor_params(self, "steer_motor", STEER_MOTOR)
        self.drive_motor = motor_params(self, "drive_motor", DRIVE_MOTOR)
        self.back_emf_in_physics = bool(p("back_emf_in_physics", True))
        self.order = list(p("command_order", list(WHEELS)))
        if sorted(self.order) != sorted(WHEELS):
            raise ValueError(f"command_order must list fl, fr, bl, br once each, got {self.order}")
        self.steer_pub = self.create_publisher(
            Float64MultiArray, p("steer_command_topic", "steer_pid_controller/commands"), 10
        )
        self.drive_pub = self.create_publisher(
            Float64MultiArray, p("drive_command_topic", "wheel_pid_controller/commands"), 10
        )
        self.start_joint_state_ingest(qos=qos_profile_sensor_data)

        self.switched = not p("switch_controllers", False)
        self.activate = list(
            p("activate_controllers", ["steer_pid_controller", "wheel_pid_controller"])
        )
        self.switch_client = self.create_client(
            SwitchController, p("switch_service", "controller_manager/switch_controller")
        )
        self.pending = None
        self.create_timer(1.0, self.try_switch)
        self.create_timer(1.0 / self.rate, self.step)

    def try_switch(self):
        if self.switched or self.pending is not None:
            return
        if not self.switch_client.service_is_ready():
            self.get_logger().info("waiting for controller_manager", throttle_duration_sec=5.0)
            return
        request = SwitchController.Request()
        request.activate_controllers = self.activate
        request.strictness = SwitchController.Request.STRICT  # retried until all exist
        request.activate_asap = True
        self.pending = self.switch_client.call_async(request)
        self.pending.add_done_callback(self._switched)

    def _switched(self, future):
        self.pending = None
        result = future.result()
        if result is not None and result.ok:
            self.switched = True
            self.get_logger().info(f"controllers active: {self.activate}")
        else:
            self.get_logger().warn("controller switch failed, retrying")

    def on_effort(self, msg):
        super().on_effort(msg)
        self.apply()  # waiting for the next tick would be delay inside the wheel loops

    def step(self):
        self.publish_feedback()
        self.apply()

    def apply(self):
        """Command the joint torques of the latest effort at the current joint speeds."""
        effort = self.current_effort() if self.switched else dict.fromkeys(JOINTS, 0.0)
        u = {joint: self.duty(joint, value) for joint, value in effort.items()}
        self.applied = dict(u)
        steer, drive = [], []
        for wheel in self.order:
            for kind, motor, out in (
                ("steer", self.steer_motor, steer),
                ("drive", self.drive_motor, drive),
            ):
                joint = f"{wheel}_{kind}"
                speed = 0.0 if self.back_emf_in_physics else self.vel.get(joint, 0.0)
                torque = motor_torque(motor, u[joint], speed)
                out.append(self.maps[joint].cmd_sign * torque)
        self.steer_pub.publish(Float64MultiArray(data=steer))
        self.drive_pub.publish(Float64MultiArray(data=drive))

    def stop_joints(self):
        zeros = [0.0] * len(self.order)
        self.steer_pub.publish(Float64MultiArray(data=zeros))
        self.drive_pub.publish(Float64MultiArray(data=zeros))


def main():
    run_node(GazeboAdapterNode, on_exit=GazeboAdapterNode.stop_joints)
