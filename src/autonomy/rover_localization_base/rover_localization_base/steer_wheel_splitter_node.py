"""Split the drive stack's joint states into one drive and steer stream per wheel.

mobility/joint_states is the same on every target, the outputs are <wheel>/steer_encoder.
"""

from rclpy.node import Node
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader
from rover_node_kit.node.parameters import NodeParameters
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.node.topic_names import JOINT_STATES
from sensor_msgs.msg import JointState

from rover_localization_base.stations import feedback_stations, load_wheels
from rover_localization_base.wheel_split import MIN_DT, EncoderSplitter


class SteerWheelSplitterNode(Node):
    def __init__(self):
        super().__init__("steer_wheel_splitter")
        self.declare_parameter("kinematics_file", GeometryLoader.default_path())
        self.declare_parameter("min_dt", MIN_DT)  # s between two outputs of one wheel
        self.declare_parameter("frame_id", "base_footprint")
        NodeParameters.guard(self, ["min_dt"], fixed=("kinematics_file", "min_dt", "frame_id"))
        _, stations = load_wheels(self.get_parameter("kinematics_file").value)
        stations = feedback_stations(stations)
        self.splitter = EncoderSplitter(stations, self.get_parameter("min_dt").value)
        self.frame_id = self.get_parameter("frame_id").value
        self.warned = set()
        self.pubs = {
            wheel: self.create_publisher(JointState, f"{wheel}/steer_encoder", 10)
            for wheel in stations
        }
        self.create_subscription(JointState, JOINT_STATES, self.on_joints, 10)

    def on_joints(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        wheels = self.splitter.step(msg.name, msg.position, msg.velocity, stamp)
        for joint in sorted(self.splitter.missing - self.warned):
            self.get_logger().warn(f"joint {joint} is not in {JOINT_STATES}")
            self.warned.add(joint)
        for wheel, (position, velocity) in wheels.items():
            out = JointState(name=["drive", "steer"])
            out.header.stamp = msg.header.stamp
            out.header.frame_id = self.frame_id
            out.position = [float(v) for v in position]
            out.velocity = [float(v) for v in velocity]
            self.pubs[wheel].publish(out)


def main():
    NodeProcess.run(SteerWheelSplitterNode)
