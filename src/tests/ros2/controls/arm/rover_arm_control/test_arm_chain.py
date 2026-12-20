"""The arm as the rover starts it: both launch files as processes, on a fake arm. A move arrives,
the brake ends one, and the loss of arm_joints stops the motors."""

import pytest

pytest.importorskip("placo")
from action_msgs.msg import GoalStatus  # noqa: E402
from rclpy.action import ActionClient  # noqa: E402
from rover_fakes.arm.fake_arm_node import FakeArmNode  # noqa: E402
from rover_msgs.action import ArmMove  # noqa: E402
from rover_msgs.srv import ArmSetZero, SetArmMode  # noqa: E402
from rover_node_kit.node.qos import LATCHED  # noqa: E402
from rover_test_utils import NodeProcess, Probe, settle, wait_for  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import Bool  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402

pytestmark = pytest.mark.rostest

NODES = {"arm_joints", "arm_mode", "arm_joint_control", "arm_ik", "arm_boards"}


class Chain:
    """The two launches, a fake arm, and a person at the controls."""

    def __init__(self):
        self.probe, self.arm = Probe("arm_chain_operator"), FakeArmNode()
        self.probe.listen("arm/joint_states", JointState, 1000)
        self.probe.listen("tf", TFMessage, 1000)
        self._brake = self.probe.create_publisher(Bool, "safety/brake", LATCHED)
        self._zero = self.probe.create_client(ArmSetZero, "arm/set_zero")
        self._move = ActionClient(self.probe, ArmMove, "arm/move")
        self.joints = NodeProcess(["ros2", "launch", "rover_joints", "arm_joints.launch.py"])
        self.controls = NodeProcess(["ros2", "launch", "rover_arm_control", "arm_nodes.launch.py"])

    def ready(self):
        """Every node up, the brake released, both zeros set."""
        self._brake.publish(Bool(data=False))
        wait_for(lambda: set(self.probe.get_node_names()) >= NODES, 30, "the nodes")
        wait_for(self._zero.service_is_ready, 10, "arm/set_zero")
        wait_for(self._move.server_is_ready, 20, "arm/move")
        for joint, angle in (("shoulder", 0.1), ("elbow", 0.4)):
            wait_for(lambda j=joint, a=angle: self.zero(j, a), 10, f"the zero of the {joint}")
        wait_for(lambda: self.angles(), 5, "arm/joint_states")

    def zero(self, joint, angle):
        future = self._zero.call_async(ArmSetZero.Request(joint=joint, angle=[angle]))
        wait_for(future.done, 5, "the answer")
        return future.result().success

    def angles(self):
        states = self.probe.messages("arm/joint_states")
        return dict(zip(states[-1].name, states[-1].position, strict=True)) if states else None

    def mode(self, name):
        assert self.probe.call(SetArmMode, "arm/set_mode", SetArmMode.Request(mode=name)).success

    def brake(self, on):
        self._brake.publish(Bool(data=on))

    def move(self, **goal):
        """The future of the result of one move."""
        sent = self._move.send_goal_async(ArmMove.Goal(**goal))
        wait_for(sent.done, 5, "the answer of arm/move")
        return sent.result().get_result_async()

    def rates(self):
        return [drive.turn_rate for drive in self.arm.drives.values()]

    def stop(self):
        self.controls.stop()
        self.joints.stop()


@pytest.fixture
def chain(ros):
    made = Chain()
    try:
        with ros.running(made.probe, made.arm):
            made.ready()
            yield made
    finally:
        made.stop()


def result(future, timeout=20.0):
    wait_for(future.done, timeout, "the result")
    return future.result()


@pytest.mark.limit(120)
def test_the_arm_moves_stops_for_the_brake_and_stops_when_its_joints_die(chain):
    assert "not ik" in result(chain.move(y=0.4, z=0.6)).result.message
    chain.mode("ik")
    settle(0.5)
    far = result(chain.move(y=9.0, z=9.0, check_only=True)).result
    assert not far.success and "out of reach" in far.message

    first = result(chain.move(y=-0.45, z=0.2))
    assert first.status == GoalStatus.STATUS_SUCCEEDED, first.result.message
    there = chain.angles()
    assert there != {"shoulder_pitch_joint": 0.1, "elbow_pitch_joint": 0.4}
    frames = {t.child_frame_id for m in chain.probe.messages("tf") for t in m.transforms}
    assert frames and all(name.startswith("arm/") for name in frames)

    moving = chain.move(y=-0.3, z=0.5)
    wait_for(lambda: any(chain.rates()), 8, "the motion")
    chain.brake(True)
    stopped = result(moving, 3.0)
    assert stopped.status == GoalStatus.STATUS_ABORTED and "brake" in stopped.result.message
    wait_for(lambda: not any(chain.rates()), 1.5, "the stop")
    chain.brake(False)
    settle(0.5)

    moving = chain.move(y=-0.3, z=0.5)
    wait_for(lambda: any(chain.rates()), 8, "the motion")
    chain.joints.kill_group()
    wait_for(lambda: not any(chain.rates()), 2.0, "the stop by the watchdog")
    assert not result(moving, 5.0).result.success
