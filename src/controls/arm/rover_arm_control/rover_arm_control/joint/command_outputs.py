"""The four arm command topics of rover_actuators, from the eight motor values."""

from rover_msgs.msg import ArmCommand, BaseCommand, GripperCommand, WristCommand

# placeholder of each command topic, the same in config/names.yaml
TOPICS = {
    "wrist": "wrist_command",
    "base": "base_command",
    "gripper": "gripper_command",
    "joint": "joint_command",
}


class CommandOutputs:
    """Publishes the arm commands while the arm moves, then `idle_zeros` zeros, then nothing, so
    the boards' own timeouts take over.

    A zero stops every velocity and keeps the gripper servo where it was last sent. Values are
    sent as floats. Shoulder and elbow go out in velocity control.

    Example:
        outputs = CommandOutputs(node, TOPICS, idle_zeros=5)
        outputs.send(MotorSplit(WristMix(), inverts).motors(values), active=True)
        outputs.stop()
        outputs.zero()  # the stick is at rest after a stop: unlock the boards
    """

    def __init__(self, node, topics, idle_zeros):
        self._clock = node.get_clock()
        self._wrist = node.create_publisher(WristCommand, topics["wrist"], 10)
        self._base = node.create_publisher(BaseCommand, topics["base"], 10)
        self._gripper = node.create_publisher(GripperCommand, topics["gripper"], 10)
        self._joint = node.create_publisher(ArmCommand, topics["joint"], 10)
        self._idle_zeros = idle_zeros
        self._idle_sent = idle_zeros  # quiet until the arm first moves
        self._servo = 0.0  # the servo position last sent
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
        """One zero on every topic, the servo held, once anything was sent. Then quiet."""
        if self.used:
            self.zero()
        self._idle_sent = self._idle_zeros

    def zero(self):
        """One zero on every topic, the servo held, even before anything was sent. Then quiet.

        A zero is what unlocks the actuator boards after their start or an e-stop.
        """
        self._publish({"gripper_servo": self._servo})
        self._idle_sent = self._idle_zeros

    def _publish(self, motors):
        def value(name):
            return float(motors.get(name, 0.0))

        stamp = self._clock.now().to_msg()
        self._servo = value("gripper_servo")
        self.used = True
        wrist = WristCommand(vel_l=value("wrist_l"), vel_r=value("wrist_r"))
        base = BaseCommand(velocity=value("base_1"), velocity_2=value("base_2"), position=0.0)
        gripper = GripperCommand(motor=value("gripper"), servo=self._servo)
        joint = ArmCommand(pos_vel=False, vel1=value("shoulder"), vel2=value("elbow"))
        for publisher, msg in (
            (self._wrist, wrist),
            (self._base, base),
            (self._gripper, gripper),
            (self._joint, joint),
        ):
            msg.header.stamp = stamp
            publisher.publish(msg)
