from rover_msgs.msg import ArmCommand, BaseCommand, GripperCommand, WristCommand

from rover_teleop.arm.arm_mixer import ArmMixer
from rover_teleop.channels.idle_gate import IdleGate
from rover_teleop.channels.jog_channel import JogChannel

# names.yaml key of the topic -> the message it carries, and the fields that stay as they are
MESSAGES = {
    "wrist_topic": (WristCommand, {}),
    "base_topic": (BaseCommand, {}),
    "gripper_topic": (GripperCommand, {}),
    "joint_topic": (ArmCommand, {"pos_vel": False}),  # velocity control
}


class ArmOutputs:
    """The arm command topics of rover_actuators, fed from the deflection of each joint.

    A command goes out on every topic while the operator moves a joint, then a few zeros and
    nothing, so the boards' own timeouts take over, as an idle drive does.

    The top value of each joint is the parameter that the gain of its context names, times the
    speed scale in use.

    Example:
        context = ArmContext.make()
        outputs = ArmOutputs(node, context, ArmContext.JOINTS, topics, (2.0, 4.0, 5))
        outputs.send({"shoulder": 1.0}, scale=0.3, dt=0.02, engaged=True)
    """

    def __init__(self, node, context, joints, topics, timing):
        """`timing`: the ramp and the stop ramp in 1/s, and the idle zeros."""
        ramp, stop_ramp, idle_zeros = timing
        self._node = node
        self._context = context
        self._mixer = ArmMixer(joints, ramp, stop_ramp)
        holds = {(joint.topic, joint.field) for joint in joints if joint.position}
        self._channels = {}
        for topic, fields in self._mixer.fields().items():
            message, fixed = MESSAGES[topic]
            kept = [f for f in fields if (topic, f) in holds]
            self._channels[topic] = JogChannel(node, topics[topic], message, fields, kept, fixed)
        self._idle = IdleGate(idle_zeros)
        self.used = False  # whether any command went out, so that leaving needs a stop

    def send(self, deflections, scale, dt, engaged, braking=False):
        """Publish one command. engaged=False lets an idle stream of zeros end."""
        tops = {
            name: gain.value(self._node.get_parameter(gain.limit).value, scale)
            for name, gain in self._context.gains.items()
        }
        values = self._mixer.step(deflections, tops, dt, braking)
        if not self._idle.passes(engaged, self._mixer.moving(values)):
            return
        self.used = True
        for topic, found in values.items():
            self._channels[topic].send(found)

    def reset(self):
        """Stop the ramps at zero, as after an e-stop or a switch to another context."""
        self._mixer.reset()

    def stop(self):
        """One zero on every topic that was used, for a switch or for leaving."""
        if self.used:
            for channel in self._channels.values():
                channel.stop()
