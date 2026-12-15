"""The arm command topics, from the six motor values."""

from rover_msgs.msg import ArmCommand, BaseCommand, WristCommand
from sensor_msgs.msg import JointState

# placeholder of each command topic, the same in config/names.yaml
TOPICS = {
    "motor": "motor_command",
    "wrist": "wrist_command",
    "base": "base_command",
    "joint": "joint_command",
}
# the motors of one arm/motor_command, in the order of its JointState
MOTORS = ("wrist_l", "wrist_r", "base_1", "base_2", "shoulder", "elbow")


class CommandOutputs:
    """Publishes the arm commands while the arm moves, then `idle_zeros` zeros, then nothing, so
    the boards' own timeouts take over.

    The six motors go out as one JointState on arm/motor_command: wrist and base as -1 to 1 of full
    PWM, shoulder and elbow in rad/s at the joint, all unsigned. With `legacy_signs` (the sign of
    each duty motor) the three topics of rover_actuators are published too, with those signs
    applied and shoulder and elbow in velocity control.

    Example:
        outputs = CommandOutputs(node, TOPICS, idle_zeros=5)
        outputs.send(MotorSplit(WristMix(), inverts).motors(values), active=True)
        outputs.stop()
        outputs.zero()  # the stick is at rest after a stop: unlock the boards
    """

    def __init__(self, node, topics, idle_zeros, legacy_signs=None):
        self._clock = node.get_clock()
        self._motors = node.create_publisher(JointState, topics["motor"], 10)
        self._signs = legacy_signs
        if legacy_signs is not None:
            self._wrist = node.create_publisher(WristCommand, topics["wrist"], 10)
            self._base = node.create_publisher(BaseCommand, topics["base"], 10)
            self._joint = node.create_publisher(ArmCommand, topics["joint"], 10)
        self._idle_zeros = idle_zeros
        self._idle_sent = idle_zeros  # quiet until the arm first moves
        self.used = False  # whether any command went out, so that a stop is needed

    def send(self, motors, active):
        """Publish `motors` while `active`; once idle, only the first idle_zeros of them."""
        if active:
            self._idle_sent = 0
        elif self._idle_sent >= self._idle_zeros:
            return
        else:
            self._idle_sent += 1
        self._publish(motors)

    def stop(self):
        """One zero on every topic, once anything was sent. Then quiet."""
        if self.used:
            self.zero()
        self._idle_sent = self._idle_zeros

    def zero(self):
        """One zero on every topic, even before anything was sent. Then quiet.

        A zero is what unlocks the arm boards after their start or a brake.
        """
        self._publish({})
        self._idle_sent = self._idle_zeros

    def _publish(self, motors):
        def value(name):
            return float(motors.get(name, 0.0))

        stamp = self._clock.now().to_msg()
        self.used = True
        state = JointState(name=list(MOTORS), velocity=[value(m) for m in MOTORS])
        state.header.stamp = stamp
        self._motors.publish(state)
        if self._signs is None:
            return

        def signed(name):
            return value(name) * self._signs[name]

        wrist = WristCommand(vel_l=signed("wrist_l"), vel_r=signed("wrist_r"))
        base = BaseCommand(velocity=signed("base_1"), velocity_2=signed("base_2"), position=0.0)
        joint = ArmCommand(pos_vel=False, vel1=value("shoulder"), vel2=value("elbow"))
        for publisher, msg in ((self._wrist, wrist), (self._base, base), (self._joint, joint)):
            msg.header.stamp = stamp
            publisher.publish(msg)
