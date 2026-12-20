"""The arm command topics, from the values of the motors, the gripper's servo and the two joints."""

import math

from sensor_msgs.msg import JointState

from rover_arm_control.joint.servo_position import NONE
from rover_arm_control.motion.joint_targets import JointTargets
from rover_arm_control.motion.joint_view import NAMES

# placeholders of the command topics, the same in config/names.yaml
TOPICS = {"motor": "motor_command", "joint": "joint_cmd"}
# the motors of one arm/motor_command, in the order of its JointState
MOTORS = ("wrist_l", "wrist_r", "base_1", "base_2", "gripper")
SERVO = "gripper_servo"  # after the motors: its position, NaN for none


class CommandOutputs:
    """Publishes the arm commands while the arm moves, then `idle_zeros` zeros, then nothing, so
    the boards' own timeouts take over.

    The motors go out as one JointState on arm/motor_command: wrist, base and gripper as -1 to 1 of
    full PWM, unsigned. The last value is the position of the gripper's servo, 0 to 1, in the same
    list; NaN, as in every zero, leaves the servo alone. The shoulder and the elbow go out with them
    on arm/joint_cmd, as JointTargets.

    Example:
        outputs = CommandOutputs(node, TOPICS, idle_zeros=5)
        outputs.send(MotorSplit(WristMix(), inverts).motors(values), active=True)
        outputs.joints({"elbow": (0.1, 0.4)})    # rad/s, rad
        outputs.stop()
        outputs.zero()  # the stick is at rest after a stop: unlock the boards
    """

    def __init__(self, node, topics, idle_zeros):
        self._clock = node.get_clock()
        self._motors = node.create_publisher(JointState, topics["motor"], 10)
        self._joints = JointTargets(node, topics["joint"])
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

    def joints(self, commands):
        """Publish {joint: (velocity, position)} of the shoulder and the elbow alone."""
        self.used = True
        self._joints.send(commands)

    def forward(self, msg):
        """Pass a JointState on to the shoulder and the elbow as it is."""
        self.used = True
        self._joints.forward(msg)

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
        values = [*(value(m) for m in MOTORS), float(motors.get(SERVO, NONE))]
        state = JointState(name=[*MOTORS, SERVO], velocity=values)
        state.header.stamp = stamp
        self._motors.publish(state)
        self.joints({joint: (value(joint), math.nan) for joint in NAMES})
