"""The arm controls of the shoulder and the elbow in front of arm_joints and a fake arm.

Example:
    rig = ArmControlsRig()
    with ros.running(*rig.nodes()):
        rig.ready("ik")
        result = rig.call(ArmMove, "arm/move", ArmMove.Goal(y=0.4, z=0.9), 30.0)
"""

from arm_joints_rig import ArmJointsRig, make_arm_joints
from rclpy.action import ActionClient
from rover_arm_control.ik.arm_ik_node import ArmIkNode
from rover_arm_control.joint.arm_joint_control_node import ArmJointControlNode
from rover_arm_control.settings import PackageFiles
from rover_msgs.msg import ArmJog
from rover_node_kit.node.qos import LATCHED
from rover_test_utils import settle, wait_for
from sensor_msgs.msg import JointState
from std_msgs.msg import String


class ArmControlsRig(ArmJointsRig):
    """ArmJointsRig with the real controls in place of the ones it plays, the arm mode and a
    stick."""

    def __init__(self, ik=True):
        super().__init__()
        files = PackageFiles()
        self.control = ArmJointControlNode(cli_args=files.cli_args("arm_joint_control"))
        self.ik = ArmIkNode(cli_args=files.cli_args("arm_ik")) if ik else None
        self.joints = make_arm_joints(hold_time=0.5)
        self.jog = {}  # {axis: deflection} published at 50 Hz, None: no stick
        self._modes = self.probe.create_publisher(String, "arm/mode", LATCHED)
        self._jogs = self.probe.create_publisher(ArmJog, "arm/jog", 10)
        self.probe.listen("arm/joint_cmd", JointState, 5000)
        self.probe.create_timer(0.02, self._jog)
        self._clients = {}
        self.feedback = []

    def nodes(self):
        """Every node to run."""
        return [n for n in (self.probe, self.arm, self.joints, self.control, self.ik) if n]

    def _jog(self):
        if self.jog is not None:
            self._jogs.publish(ArmJog(**{axis: float(v) for axis, v in self.jog.items()}))

    def arm_mode(self, name):
        self._modes.publish(String(data=name))

    def ready(self, mode, **angles):
        """Both zeros set, at the angles given or at the pose of zero.yaml, and the arm mode."""
        wait_for(lambda: self.reason("shoulder") == self.reason("elbow") == "no zero", 10.0, "data")
        for joint in ("shoulder", "elbow"):
            assert self.zero(joint, angles.get(joint)).success
        wait_for(lambda: len(self.angles()) == 2, 5.0, "both joint states")
        self.arm_mode(mode)
        settle(0.5)  # every node hears the mode, and arm/joint_states is fresh

    def send(self, action, name, goal):
        """The goal handle and the future of its result."""
        if name not in self._clients:
            self._clients[name] = ActionClient(self.probe, action, name)
        client = self._clients[name]
        wait_for(client.server_is_ready, 5.0, f"the action {name}")
        future = client.send_goal_async(goal, lambda msg: self.feedback.append(msg.feedback))
        wait_for(future.done, 5.0, f"the answer of {name}")
        handle = future.result()
        assert handle.accepted
        return handle, handle.get_result_async()

    def call(self, action, name, goal, timeout):
        """Send a goal and wait for its result."""
        _, future = self.send(action, name, goal)
        return self.result(future, timeout)

    @staticmethod
    def result(future, timeout):
        wait_for(future.done, timeout, "the result")
        return future.result().result
