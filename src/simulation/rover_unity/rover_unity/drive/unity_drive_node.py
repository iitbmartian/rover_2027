"""The Unity adapter of the drive stack: it emulates the wheel boards on Unity's joints.

ros2 run rover_unity unity_adapter.py, with config/unity_drive.yaml.

Unity sends the eight joints as unity/joint_states (steering angle positive to the left, wheel speed
positive forward, rad and rad/s), so no joint needs a sign. They go out as the boards' states
(hw/<w>/state) and health. The boards' commands (hw/<w>/command) are what goes back, and that
depends on who runs the wheel loops:

    publish_effort true    the loops run in ROS: unity/effort_cmd carries the eight duties
    publish_effort false   the loops run in Unity (setpoint mode) or Unity follows cmd_vel (twist
                           mode): the duties are ignored and the states are still published

The effort array is [steer fl fr bl br, drive fl fr bl br] in command_order. The deadband, max_duty
and hysteresis are those of wheel_boards.

Unity's IMU and ground truth (unity/imu, unity/odom) go out as imu/data and odom with the ROS time.

lockstep true (rover_bringup mobility.launch.py lockstep:=true): Unity steps its physics only when
answered. This node then publishes /clock from Unity's physics time, puts the rover's link between
Unity and the controller (link.*, link/) and answers on unity/step_cmd (lockstep/) once the four
boards have a command of the stamp of the state. Stamps are Unity's physics time then, also on
imu/data and odom.
"""

from nav_msgs.msg import Odometry
from rclpy.time import Time as RosTime
from rover_drive_adapter_kit.emulation.wheel_board_emulator import WheelBoardEmulator
from rover_drive_joints.joint_names import JOINTS
from rover_node_kit.node.parameters import NodeParameters
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.values.wheels import WHEELS, WheelOrder
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64MultiArray

from rover_unity.drive.effort_array import EffortArray
from rover_unity.drive.link_report import LinkReport
from rover_unity.drive.sensor_relay import SensorRelay
from rover_unity.lockstep.lockstep_clock import LockstepClock


class UnityDriveNode(WheelBoardEmulator):
    """The node `unity_adapter`, free running or in lockstep. Zero effort on exit.

    NodeProcess.run(UnityDriveNode, on_exit=UnityDriveNode.stop)
    """

    SETTINGS_FILE = "config/unity_drive.yaml of rover_unity"

    def __init__(self, **node_kwargs):
        super().__init__("unity_adapter", **node_kwargs)
        self.link_timeout = float(NodeParameters.read(self, "link_timeout", 0.15))
        self.publish_effort = bool(NodeParameters.read(self, "publish_effort", True))
        self.order = WheelOrder.check(
            NodeParameters.read(self, "command_order", list(WHEELS)), "command_order"
        )
        self.efforts = EffortArray(self.maps, self.order)
        self.effort_pub = self.create_publisher(
            Float64MultiArray, NodeParameters.read(self, "effort_topic", "unity/effort_cmd"), 10
        )
        self.lockstep = LockstepClock.from_parameters(self, self.efforts)
        self._answered = None  # stamp of the last command set that was handed to lockstep
        # in lockstep Unity's stamps are the clock
        relay = SensorRelay(self, restamp=self.lockstep is None)
        relay.add(Imu, "imu", "unity/imu", "imu/data", ("angular_velocity", "linear_acceleration"))
        relay.add(Odometry, "odom", "unity/odom", "odom", ("pose", "twist"))
        if self.lockstep is None:
            self.start_joint_state_ingest()
            self.create_timer(1.0 / self.rate, self.step)
        self.create_timer(1.0, LinkReport(self).update)

    def on_command(self, stamp):
        """In lockstep, the four boards' commands of one stamp may release Unity's next step."""
        if self.lockstep is None:
            return
        shared = self.command_stamp()
        key = None if shared is None else (shared.sec, shared.nanosec)
        if key is None or key == self._answered:
            return
        self._answered = key
        self.lockstep.on_effort(shared, self.duties())

    def publish_sample(self, stamp, sample):
        """A sample that has crossed the link: stamped with when it was taken."""
        names = [j for j in JOINTS if j in sample.pos or j in sample.vel]
        self.pos.update(sample.pos)
        self.vel.update(sample.vel)
        self.drive_pos.update(sample.angle)
        # on the node clock (sim time in lockstep), so the link report can compare it with now
        taken = RosTime(
            nanoseconds=int(round(sample.t_sample * 1e9)), clock_type=self.get_clock().clock_type
        )
        self.src_time.update(dict.fromkeys(names, taken))
        self.mark_new(names)
        self.publish_states()

    def step(self):
        """One free running tick: send the duties to Unity."""
        if self.publish_effort:
            self.send(self.duties())

    def send(self, duties):
        """Send the board duties to Unity."""
        self.effort_pub.publish(Float64MultiArray(data=self.efforts.of(duties)))

    def stop(self):
        """Leave Unity with no effort."""
        if self.lockstep is not None:
            self.lockstep.release()
        elif self.publish_effort:
            self.effort_pub.publish(Float64MultiArray(data=[0.0] * len(JOINTS)))


def main():
    """ros2 run rover_unity unity_adapter.py"""
    NodeProcess.run(UnityDriveNode, on_exit=UnityDriveNode.stop)
