import math

from rover_msgs.msg import ArmJog

from rover_teleop.arm.arm_context import ArmContext
from rover_teleop.channels.idle_gate import IdleGate


class ArmJogChannel:
    """The operator's arm intent on arm/jog: one value in [-1, 1] for each arm axis.

    A message goes out on every tick while the operator is engaged or an axis is deflected, then
    idle_zeros zeros, then nothing, so arm_joint_control's own timeout takes over. A value outside
    [-1, 1] is clamped and one that is not a number is 0. brake asks arm_joint_control for its stop
    ramp: the dead man let go, the input lost or a stop not sent. An axis that ArmJog does not
    carry is refused by name.

    After an e-stop release or an arm mode change arm_joint_control holds the arm until it hears a
    jog at rest. rest_again lets idle_zeros more zeros out from the next send that is at rest; a
    send with an axis deflected carries the deflection as usual, and no zero.

    Example:
        jog = ArmJogChannel(node, "arm/jog", idle_zeros=5)
        jog.send({"wrist_roll": 1.0}, engaged=True, brake=False)
        jog.rest_again()  # the e-stop was released
    """

    def __init__(self, node, topic, idle_zeros):
        self._clock = node.get_clock()
        self._publisher = node.create_publisher(ArmJog, topic, 10)
        self._idle = IdleGate(idle_zeros)
        self._used = False  # whether any message went out, so that leaving needs a stop

    def send(self, deflections, engaged, brake):
        """Publish one message, unless the idle stream has ended."""
        values = {axis: self._clean(value) for axis, value in deflections.items()}
        unknown = set(values) - set(ArmContext.AXES)
        if unknown:
            raise ValueError(f"arm/jog has no axis {', '.join(sorted(unknown))}")
        if not self._idle.passes(engaged, any(values.values())):
            return
        self._publish(values, brake)

    def rest_again(self):
        """Send idle_zeros zeros again once the axes are at rest, so arm_joint_control hears one."""
        self._idle.restart()

    def stop(self):
        """One zero with the brake, if anything was sent: the arm stops with its stop ramp."""
        if self._used:
            self._publish({}, brake=True)

    def _publish(self, values, brake):
        msg = ArmJog(**values, brake=bool(brake))
        msg.header.stamp = self._clock.now().to_msg()
        self._publisher.publish(msg)
        self._used = True

    @staticmethod
    def _clean(value):
        value = float(value)
        return max(-1.0, min(1.0, value)) if math.isfinite(value) else 0.0
