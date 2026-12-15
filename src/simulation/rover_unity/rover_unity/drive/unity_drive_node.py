"""The Unity adapter of the drive stack: Unity joint states to feedback, efforts to Unity.

ros2 run rover_unity unity_adapter.py, with config/unity_drive.yaml.

Unity sends the eight joints as unity/joint_states (steering angle positive to the left, wheel speed
positive forward, rad and rad/s), so no joint needs a sign. What goes back depends on who runs the
wheel loops:

    publish_effort true    the loops run in ROS: unity/effort_cmd carries the eight efforts
    publish_effort false   the loops run in Unity (setpoint mode) or Unity follows cmd_vel (twist
                           mode), so nothing is sent here

The effort array is [steer fl fr bl br, drive fl fr bl br] in command_order, rescaled with deadband
and max_duty like on every other target.

unity/rover_model (latched, repeated every second) says which rover Unity shows, parameter
rover_model.

Unity's IMU and ground truth (unity/imu, unity/odom) go out as imu/data and odom with the ROS time.

lockstep true (rover_bringup mobility.launch.py lockstep:=true): Unity steps its physics only when
answered. This node then publishes /clock from Unity's physics time, puts the rover's link between
Unity and the controller (link.*, link/) and answers on unity/step_cmd (lockstep/).
Stamps are Unity's physics time then, also on imu/data and odom.
"""

from nav_msgs.msg import Odometry
from rclpy.time import Time as RosTime
from rover_drive_adapter_kit.adapter_node import AdapterNode
from rover_drive_joints.joint_names import JOINTS
from rover_msgs.msg import WheelFeedback
from rover_node_kit.node.parameters import NodeParameters
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.values.wheels import WHEELS, WheelOrder
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64MultiArray, String

from rover_unity.drive.effort_array import EffortArray
from rover_unity.drive.link_report import LinkReport
from rover_unity.drive.sensor_relay import SensorRelay
from rover_unity.lockstep.lockstep_clock import LockstepClock


class UnityDriveNode(AdapterNode):
    """The node `unity_adapter`, free running or in lockstep. Zero effort on exit.

    NodeProcess.run(UnityDriveNode, on_exit=UnityDriveNode.stop)
    """

    SOURCE = WheelFeedback.SOURCE_UNITY
    SETTINGS_FILE = "config/unity_drive.yaml of rover_unity"

    def __init__(self, **node_kwargs):
        super().__init__("unity_adapter", **node_kwargs)
        self.publish_effort = bool(NodeParameters.read(self, "publish_effort", True))
        self.order = WheelOrder.check(
            NodeParameters.read(self, "command_order", list(WHEELS)), "command_order"
        )
        self.efforts = EffortArray(self.maps, self.order)
        self.effort_pub = self.create_publisher(
            Float64MultiArray, NodeParameters.read(self, "effort_topic", "unity/effort_cmd"), 10
        )
        self.announce_rover(NodeParameters.read(self, "rover_model", "old"))
        self.lockstep = LockstepClock.from_parameters(self, self.efforts)
        # in lockstep Unity's stamps are the clock
        relay = SensorRelay(self, restamp=self.lockstep is None)
        relay.add(Imu, "imu", "unity/imu", "imu/data", ("angular_velocity", "linear_acceleration"))
        relay.add(Odometry, "odom", "unity/odom", "odom", ("pose", "twist"))
        if self.lockstep is None:
            self.start_joint_state_ingest()
            self.create_timer(1.0 / self.rate, self.step)
        self.create_timer(1.0, LinkReport(self).update)

    def announce_rover(self, model):
        """Tell Unity which rover to show: latched, and again every second.

        The latched value can reach the endpoint before Unity's subscriber is ready, so a Unity that
        presses Play late would hear nothing. Unity ignores a repeat of the model it already shows.
        """
        self.model_pub = self.create_publisher(String, "unity/rover_model", LATCHED)
        message = String(data=model)
        self.model_pub.publish(message)
        self.create_timer(1.0, lambda: self.model_pub.publish(message))

    def on_effort(self, msg):
        """In lockstep a new effort may release Unity's next step."""
        super().on_effort(msg)
        if self.lockstep is None:
            return
        effort = {j: self.duty(j, self.u.get(j, 0.0)) for j in JOINTS}
        self.applied = effort
        self.lockstep.on_effort(msg.header.stamp, effort)

    def publish_sample(self, stamp, sample):
        """A sample that has crossed the link: stamped with its arrival, sampled earlier."""
        names = [j for j in JOINTS if j in sample.pos or j in sample.vel]
        self.pos.update(sample.pos)
        self.vel.update(sample.vel)
        self.drive_pos.update(sample.angle)
        self.mark_new(names)
        arrived = self.src_time
        taken = RosTime(nanoseconds=int(round(sample.t_sample * 1e9)))
        self.src_time = dict.fromkeys(names, taken)
        self._publish(stamp, names)
        self.src_time = arrived

    def step(self):
        """One free running tick: publish the feedback and send the effort."""
        self.publish_feedback()
        if self.publish_effort:
            self.send(self.current_effort())

    def send(self, effort):
        """Shape the efforts like every other target and send them to Unity."""
        u = {joint: self.duty(joint, value) for joint, value in effort.items()}
        self.applied = dict(u)
        self.effort_pub.publish(Float64MultiArray(data=self.efforts.of(u)))

    def stop(self):
        """Leave Unity with no effort."""
        if self.lockstep is not None:
            self.lockstep.release()
        elif self.publish_effort:
            self.effort_pub.publish(Float64MultiArray(data=[0.0] * len(JOINTS)))


def main():
    """ros2 run rover_unity unity_adapter.py"""
    NodeProcess.run(UnityDriveNode, on_exit=UnityDriveNode.stop)
