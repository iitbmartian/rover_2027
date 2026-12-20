"""The base of the adapters of a simulator: efforts in as duties, the simulator's joints out.

    mobility/effort_cmd  -->  the adapter  --duties-->  the simulated wheels
    the simulated wheels  -->  the adapter  -->  mobility/joint_states, mobility/joint_health

The adapter takes the effort as wheel_joints does (EffortIntake: timeout, deadband, hysteresis,
max_duty, cmd_sign) and gives the joints back as wheel_joints does (FeedbackNode: only with all four
steering joints). Everything above it is the same on every target.
"""

import math

from rover_drive_joints.joint_names import JOINTS
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from sensor_msgs.msg import JointState

from rover_drive_adapter_kit.adapter_node import AdapterNode
from rover_drive_adapter_kit.simulator.joint_ingest import JointIngest
from rover_drive_adapter_kit.simulator.joint_map import JointMap

MAP_KEYS = ("name", "topic", "sign", "scale", "offset", "field")


class SimulatorAdapter(AdapterNode):
    """Node base of the simulator adapters.

    A subclass drives its simulated wheels from `duties()`, fills pos (steering angle), vel (every
    joint's rate), drive_pos and src_time, then calls publish_feedback. One that reads the
    simulator's JointState calls start_joint_state_ingest.

    Settings: those of AdapterNode, plus feedback_topic (INGESTS_JOINT_STATES only) and
    joints.<joint>.name, topic, sign, scale, offset, field of the joint maps.

    Example:
        class EchoNode(SimulatorAdapter):
            def step(self):
                self.vel.update(self.duties())
                self.publish_feedback()
    """

    JOINT_KEYS = (*AdapterNode.JOINT_KEYS, *MAP_KEYS)
    # False: the target fills the joints itself, so it needs no feedback_topic
    INGESTS_JOINT_STATES = True
    # False: the subclass calls publish_feedback on its own timer, for a simulator that reports
    # faster than the states are wanted
    PUBLISH_ON_INGEST = True

    def __init__(self, name, joint_defaults=None, **node_kwargs):
        super().__init__(name, **node_kwargs)
        default_topic = self._feedback_topic() if self.INGESTS_JOINT_STATES else None
        self._read_joint_maps(default_topic, joint_defaults or {})

    def _feedback_topic(self):
        return RequiredSettings(self, self.SETTINGS_FILE).read("feedback_topic")

    def _read_joint_maps(self, default_topic, joint_defaults):
        self.maps = {}
        for joint in JOINTS:
            settings = {"name": joint, "topic": default_topic}
            settings.update(joint_defaults.get(joint, {}))
            settings.update(
                {
                    k: v
                    for k, v in NodeParameters.group(self, f"joints.{joint}").items()
                    if k in MAP_KEYS
                }
            )
            for key in ("sign", "scale", "offset"):
                if key in settings and not math.isfinite(float(settings[key])):
                    raise ValueError(f"parameter joints.{joint}.{key} must be a finite number")
            self.maps[joint] = JointMap(joint, **settings)

    def start_joint_state_ingest(self, qos=10):
        """Subscribe every topic the joint maps name."""
        topics = sorted({m.topic for m in self.maps.values()})
        for topic in topics:
            self.create_subscription(JointState, topic, lambda m, t=topic: self.ingest(t, m), qos)
        self.get_logger().info(f"joints from {topics}")

    def ingest(self, topic, msg):
        """Take a JointState of the simulator, and publish the joints it completes."""
        JointIngest(self).take(topic, msg)
        if self.PUBLISH_ON_INGEST:
            self.publish_feedback()
