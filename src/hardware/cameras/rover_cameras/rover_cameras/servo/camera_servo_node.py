"""Turn the cameras: the cameras/jog_servo action for every board, angles in cameras/joint_states.

Jogging moves hardware, so it is refused while the e-stop is engaged.
"""

import math
import threading

from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rover_msgs.action import JogCameraServo
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.safety.estop_follower import EstopFollower
from sensor_msgs.msg import JointState

from rover_cameras.servo.board import ServoBoard
from rover_cameras.servo.rig import SERVOS, ServoRig

SOURCE = "config/cameras.yaml"


class CameraServoNode(Node):
    def __init__(self, make_board=ServoBoard, **node_kwargs):
        super().__init__("camera_servo", **node_kwargs)
        settings = RequiredSettings(self, SOURCE)
        names = list(settings.read("camera_names"))
        port = int(settings.read("servo_port"))
        timeout = float(settings.read("servo_timeout"))
        max_step = int(settings.read("max_step_deg"))
        step_delay = float(settings.read("step_delay"))
        numbers = ["servo_port", "servo_timeout", "max_step_deg", "step_delay"]
        NodeParameters.guard(self, numbers, positive=numbers, fixed=numbers)
        boards = {
            n: make_board(str(settings.read(f"cameras.{n}.address")), port, timeout) for n in names
        }
        self.rig = ServoRig(boards, max_step, step_delay)
        self.angles = {}  # joint name -> rad
        self.lock = threading.Lock()

        self.joints = self.create_publisher(JointState, "cameras/joint_states", 10)
        # engaged until safety/estop says otherwise; estop_timeout 0 runs without an estop node
        follower_timeout = float(settings.read("estop_timeout"))
        self.engaged = follower_timeout > 0.0
        EstopFollower(self, self.on_estop, source=SOURCE)
        group = ReentrantCallbackGroup()
        self.server = ActionServer(
            self, JogCameraServo, "cameras/jog_servo", self.execute, callback_group=group
        )
        # asked in the background: a silent board must not delay the node
        self.closing = threading.Event()
        self.first_read = threading.Thread(target=self.read_all, daemon=True)
        self.first_read.start()

    def on_estop(self, engaged):
        self.engaged = engaged

    def read_all(self):
        for name in self.rig.boards:
            for servo in SERVOS:
                if self.closing.is_set():
                    return
                angle = self.rig.read(name, servo)
                if angle is not None and not self.closing.is_set():
                    self.publish_angle(name, servo, angle)

    def publish_angle(self, camera, servo, degrees):
        with self.lock:
            self.angles[f"{camera}_{SERVOS[servo]}"] = math.radians(degrees)
            msg = JointState(name=list(self.angles), position=list(self.angles.values()))
        msg.header.stamp = self.get_clock().now().to_msg()
        self.joints.publish(msg)

    def destroy_node(self):
        # the first read must have ended before the publisher it uses is gone
        self.closing.set()
        self.first_read.join()
        super().destroy_node()

    def execute(self, goal_handle):
        goal = goal_handle.request

        def on_step(degrees):
            self.publish_angle(goal.camera, goal.servo, degrees)
            goal_handle.publish_feedback(JogCameraServo.Feedback(angle=math.radians(degrees)))

        jog = self.rig.jog(
            goal.camera,
            goal.servo,
            math.degrees(goal.delta),
            stopped=lambda: self.engaged,
            on_step=on_step,
        )
        angle = math.nan if jog.angle is None else math.radians(jog.angle)
        result = JogCameraServo.Result(success=jog.success, angle=angle, message=jog.message)
        if jog.success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result


def main():
    NodeProcess.run(CameraServoNode, make_executor=MultiThreadedExecutor)
