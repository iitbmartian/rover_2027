import math
import time
from dataclasses import asdict

from rosgraph_msgs.msg import Clock
from rover_drive_adapter.joints.joint_names import DRIVE_JOINTS, JOINTS, STEER_JOINTS
from rover_node_kit.node.parameters import NodeParameters
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from rover_unity.link.link_config import LinkConfig
from rover_unity.link.link_emulator import LinkEmulator
from rover_unity.lockstep.lockstep import Lockstep


class LockstepClock:
    """The ROS side of lockstep: Unity's states in, /clock, feedback and step answers out.

    clock = LockstepClock.from_parameters(node, efforts)  # None unless lockstep is true
    """

    def __init__(self, node, efforts, machine, emulator, step_topic):
        self._node = node
        self._efforts = efforts
        self._machine = machine
        self._step_pub = node.create_publisher(Float64MultiArray, step_topic, 10)
        self._clock_pub = node.create_publisher(Clock, "clock", 10)
        node.create_subscription(
            JointState,
            NodeParameters.read(node, "feedback_topic", "unity/joint_states"),
            self.on_state,
            50,
        )
        node.create_timer(0.02, lambda: self.answer(machine.check(time.monotonic())))
        kind = "no delay" if emulator.cfg.is_zero() else "the rover's"
        node.get_logger().info(
            f"lockstep: /clock is Unity's physics time, link: {kind}, {asdict(emulator.cfg)}"
        )

    @classmethod
    def from_parameters(cls, node, efforts):
        """Declare the lockstep parameters; ValueError for values that cannot work."""

        def p(name, default):
            return NodeParameters.read(node, name, default)

        wanted = bool(p("lockstep", False))
        step_topic = p("step_topic", "unity/step_cmd")
        physics_dt = float(p("physics_dt", 0.005))  # RoverSolverSettings: 200 Hz
        max_step = float(p("max_step", 0.01))
        reply_timeout = float(p("reply_timeout", 0.2))
        link = {k: p(f"link.{k}", v) for k, v in asdict(LinkConfig()).items()}
        if not wanted:
            return None
        if not node.publish_effort:
            raise ValueError("parameter lockstep needs publish_effort: the loops run in ROS")
        if not 0.0 < physics_dt <= max_step or reply_timeout <= 0.0:
            raise ValueError("lockstep needs 0 < physics_dt <= max_step and reply_timeout > 0")
        emulator = LinkEmulator(
            LinkConfig.from_dict(link), STEER_JOINTS, DRIVE_JOINTS, tol=0.5 * physics_dt
        )
        machine = Lockstep(emulator, node.effort_timeout, physics_dt, max_step, reply_timeout)
        return cls(node, efforts, machine, emulator, step_topic)

    @staticmethod
    def seconds(stamp):
        """A message stamp in seconds."""
        return stamp.sec + stamp.nanosec * 1e-9

    def on_state(self, msg):
        """A stamped joint state of Unity: advance /clock and publish what crossed the link."""
        node = self._node
        t = self.seconds(msg.header.stamp)
        if t <= 0.0:
            node.get_logger().error("lockstep needs stamped joint states", once=True)
            return
        if self._machine.t is None or t > self._machine.t:
            self._clock_pub.publish(Clock(clock=msg.header.stamp))
        samples, reply = self._machine.on_state(t, *self._joints(msg), time.monotonic())
        for sample in samples:
            node.publish_sample(msg.header.stamp, sample)
        self.answer(reply)

    def _joints(self, msg):
        """(steer angles, joint rates, wheel angles) of the finite values in the message."""
        node = self._node
        pos, vel, angle = {}, {}, {}
        for m in node.maps.values():
            if m.name not in msg.name:
                continue
            i = msg.name.index(m.name)
            node.src_time[m.joint] = node.get_clock().now()
            if i < len(msg.velocity) and math.isfinite(msg.velocity[i]):
                vel[m.joint] = m.rate(msg.velocity[i])
            if i < len(msg.position) and math.isfinite(msg.position[i]):
                if m.is_steer:
                    pos[m.joint] = m.value(msg.position[i])
                else:
                    angle[m.joint] = m.rate(msg.position[i])
        return pos, vel, angle

    def on_effort(self, stamp, effort):
        """The controller's effort, stamped like the sample it answers."""
        self.answer(self._machine.on_command(self.seconds(stamp), effort))

    def answer(self, reply):
        """Publish a reply (t, duration, effort) of the Lockstep, if there is one."""
        if reply is None:
            return
        t, duration, effort = reply
        self._step_pub.publish(Float64MultiArray(data=[t, duration, *self._efforts.of(effort)]))

    def release(self):
        """Let Unity step on with no effort, for the node's exit."""
        if self._machine.t is not None:
            self.answer((self._machine.t, self._machine.max_step, dict.fromkeys(JOINTS, 0.0)))
