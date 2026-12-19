"""What every operator front end shares: the outputs, the stop, the mode, the context and the scale.

The brake is owned by the brake node of rover_safety. A press here only calls the request service,
and the node follows the stop topic. A teleop that starts sends nothing about it. A stop press
zeroes the outputs at once. If the service is not up the stop is sent again on every tick until it
is answered, the outputs stay zero, and the front end shows STOP NOT SENT (stop_unsent) beside the
log line. A release is sent once.

The steering modes are defined by mobility. This learns them from mobility/steer_modes and asks
for one through the service mobility/set_steer_mode. The arm modes are defined by arm_mode of
rover_arm_control in the same way: learned from arm/modes and arm/mode, asked for through
arm/set_mode. The arm gets only the operator's intent, one value per axis on arm/jog.

The operator controls one context at a time, the drive or the arm. A button or key switches: the
context that was in use stops once, the new one waits for centred input, and the choice is
announced on the context topic and in the log. The speed scale is the drive's alone. Every value
comes from the YAML files of this package and configs/mobility/limits.yaml, and a missing one stops
the node by name.
"""

import time

from geometry_msgs.msg import Twist
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rover_msgs.msg import ArmModes, SteerModes
from rover_msgs.srv import SetArmMode
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.safety.brake_client import BrakeClient
from rover_node_kit.safety.brake_follower import BrakeFollower
from std_msgs.msg import Float64, String

from rover_teleop.arm.arm_context import ArmContext
from rover_teleop.channels.arm_jog_channel import ArmJogChannel
from rover_teleop.channels.choice_channel import ChoiceChannel
from rover_teleop.channels.idle_gate import IdleGate
from rover_teleop.channels.rate_channel import RateChannel
from rover_teleop.channels.twist_channel import TwistChannel
from rover_teleop.mapping.context_switch import ContextSwitch
from rover_teleop.mapping.drive_context import DriveContext
from rover_teleop.mapping.learned_modes import LearnedModes
from rover_teleop.mapping.operator_settings import OperatorSettings
from rover_teleop.shaping.centre_gate import CentreGate
from rover_teleop.shaping.speed_scale import SpeedScale


class OperatorNode(Node):
    """Base of the front ends. A subclass turns its device into calls on this.

    Example:
        class FootPedal(OperatorNode):
            def __init__(self, **node_kwargs):
                super().__init__("teleop_pedal", **node_kwargs)
    """

    def __init__(self, node_name, profile=None, **node_kwargs):
        super().__init__(node_name, **node_kwargs)
        self.profile = profile or DriveContext.make()
        self.arm_profile = ArmContext.make()
        settings = OperatorSettings(self, (self.profile, self.arm_profile))
        self.read_setting = read = settings.read  # also for the settings of a front end
        names = settings.names
        self.speed = SpeedScale(read("speed_scale"))  # the drive's: the arm gets intent alone
        self.contexts = ContextSwitch((self.profile.name, self.arm_profile.name))
        self.centre = CentreGate()
        self.motion = TwistChannel(self, names["cmd_topic"], names["frame_id"])
        self.jog_rate = RateChannel(self, names["jog_topic"])
        self.idle = IdleGate(read("idle_zeros"))
        self.arm_jog = ArmJogChannel(self, names["arm_jog_topic"], read("idle_zeros"))
        self.mode_channel = ChoiceChannel(self, names["mode_service"])
        self.modes = LearnedModes(self.profile.gains)
        self.create_subscription(SteerModes, names["modes_topic"], self.on_modes, LATCHED)
        self.create_subscription(String, names["mode_topic"], self.on_mode, LATCHED)
        self.arm_mode_channel = ChoiceChannel(
            self, names["arm_mode_service"], service_type=SetArmMode, label="arm mode"
        )
        self.arm_modes = ()  # the arm modes on offer, empty until arm_mode has published them
        self.arm_mode = ""  # the arm mode in use, empty until arm_mode has reported it
        self._arm_mode_unknown_logged = False
        self.create_subscription(ArmModes, names["arm_modes_topic"], self.on_arm_modes, LATCHED)
        self.create_subscription(String, names["arm_mode_topic"], self.on_arm_mode, LATCHED)
        self.create_subscription(Float64, names["aim_topic"], self._on_aim, 10)
        self._announced = self.create_publisher(String, names["context_topic"], LATCHED)
        self.brake = False  # what the brake node says
        self._released = None  # s, when the brake was last released
        self.stop_client = BrakeClient(
            self,
            1.0 / read("update_rate"),
            service=names["request_service"],
            on_unsent=self._stop_unsent_changed,
        )
        BrakeFollower(self, self._apply_brake, topic=names["brake_topic"])

        self.mode = ""  # the mode mobility reports, empty until it has
        self.aim = 0.0  # rad, the angle the receiver integrated from the jog output
        self.recentre = False  # sweeping the aim to zero
        self.dt = 1.0 / read("update_rate")
        self._announce(self.active_context)

    def wall_timer(self, period, callback):
        """A timer on the steady clock: a person's input does not wait for /clock."""
        return self.create_timer(period, callback, clock=Clock(clock_type=ClockType.STEADY_TIME))

    @staticmethod
    def wall_time():
        """Seconds on the steady clock, the time of every input's age."""
        return time.monotonic()

    @property
    def active_context(self):
        """The context in use: "drive" or "arm". Not `context`: Node has a property of that name."""
        return self.contexts.current

    @property
    def scale(self):
        """The part of full drive speed in use."""
        return self.speed.value

    def gains(self):
        """The Gain of (linear x, linear y, angular z) in the current mode. Every output is off
        until the mode is known.
        """
        return tuple(self.profile.gain(n) for n in self.modes.roles(self.mode))

    def full(self, gain, boost=1.0):
        """The command at full deflection of an output, 0 when it is off."""
        if not gain.limit:
            return 0.0
        return gain.value(self.get_parameter(gain.limit).value, self.scale, boost)

    def turn_for_travel(self, speed, turn):
        """The angular command for a forward `speed`: flipped while going backwards when the
        turn follows the travel (ackermann), so the operator steers as in a car."""
        speed_gain, _, turn_gain = self.gains()
        backwards = speed_gain.limit and speed < 0.0
        return -turn if turn_gain.follows_travel and backwards else turn

    @property
    def jogging(self):
        """True in a mode whose angular output is a rate the receiver integrates."""
        return self.gains()[2].jog

    def _on_aim(self, msg):
        self.aim = msg.data

    @property
    def stop_unsent(self):
        """True while a stop that was pressed has not reached the brake service."""
        return self.stop_client.stop_unsent

    def toggle_brake(self):
        """X, the BRAKE button or the joystick button: ask for a stop, or for a release of the stop.
        The brake node decides, and this follows its answer. A stop press zeroes the outputs first.
        """
        if self.brake:
            self.stop_client.release()
        else:
            self.send_stop()
            self.stop_client.stop()

    def _stop_unsent_changed(self, unsent):
        log = self.get_logger()
        if unsent:
            log.error("STOP NOT SENT: the brake service did not take it, sending again each tick")
            self.send_stop()
        else:
            log.warn("the stop was sent")
        self.brake_changed()

    def _apply_brake(self, on):
        if on:
            self.stop_client.stopped()
        if on != self.brake:
            self.brake = on
            self.recentre = False
            if not on:
                self._released = self.wall_time()
                self.arm_jog.rest_again()  # arm_joint_control waits for a jog at rest
            self.brake_changed()

    def brake_changed(self):
        """A front end drops its held keys and shows the new state."""

    def change_scale(self, direction):
        """One step faster (+1) or slower (-1) of the drive. In the arm context it does nothing."""
        if self.active_context != self.profile.name:
            return
        self.speed.step(direction, self.get_parameter("speed_scale_step").value)

    def toggle_context(self):
        """Change between drive and arm. The one in use stops once, and the other waits for the
        input to be centred before it moves.
        """
        self.stop_context()
        self.recentre = False
        self.centre.close()
        self._announce(self.contexts.step())
        self.context_changed()

    def stop_context(self):
        """One zero on the outputs of the context in use."""
        if self.active_context == self.arm_profile.name:
            self.arm_jog.stop()
        else:
            self.send_stop_drive()

    def context_changed(self):
        """A front end drops what it held under the old context."""

    def _announce(self, name):
        self._announced.publish(String(data=name))
        self.get_logger().info(f"control: {name}")

    def on_modes(self, msg):
        """Learn the modes on offer from mobility/steer_modes."""
        rows = [(m.name, m.linear_x, m.linear_y, m.angular_z) for m in msg.modes]
        for role in self.modes.learn(rows):
            self.get_logger().warn(f"steer modes: no gain for the role {role}, taken as none")

    def on_mode(self, msg):
        """Follow the mode in use, as mobility/steer_mode reports it."""
        if msg.data != self.mode:
            self.mode = msg.data
            self.recentre = False
            self.mode_changed()

    def mode_changed(self):
        """Mobility reports another mode. A front end drops what it held under the old one."""

    def request_mode(self, name):
        """Ask mobility for a mode. The mode in use changes when it reports it, not here."""
        self.mode_channel.choose(name)

    def request_next_mode(self):
        """Ask for the mode after the current one."""
        name = self.modes.after(self.mode)
        if name:
            self.request_mode(name)

    def on_arm_modes(self, msg):
        """Learn the arm modes on offer from arm/modes."""
        self.arm_modes = tuple(msg.modes)

    def on_arm_mode(self, msg):
        """Follow the arm mode in use, as arm/mode reports it. A new mode is followed by zeros on
        arm/jog while the arm axes are at rest: arm_joint_control waits for one in joint mode."""
        if msg.data != self.arm_mode:
            self.arm_jog.rest_again()
        self.arm_mode = msg.data

    def request_next_arm_mode(self):
        """Ask arm_mode for the arm mode after the one in use, wrapping round. Nothing until both
        the modes on offer and the mode in use are known; the first such press is logged."""
        if self.arm_mode not in self.arm_modes:
            if not self._arm_mode_unknown_logged:
                self._arm_mode_unknown_logged = True
                self.get_logger().warn("arm mode: the arm modes are not known yet, nothing asked")
            return
        index = self.arm_modes.index(self.arm_mode)
        self.arm_mode_channel.choose(self.arm_modes[(index + 1) % len(self.arm_modes)])

    def send(self, twist, engaged=True):
        """Publish one drive command. engaged=False lets an idle stream of zeros end.

        In a jog mode the angular value is the rate for the jog topic, and the velocity command,
        which always means body motion, carries no turn.
        """
        if self.stop_unsent:
            twist, engaged = Twist(), False
        if not engaged and self._just_released():
            self.idle.restart()
        if not self.idle.passes(engaged, twist != Twist()):
            return
        if self.jogging:
            self.jog_rate.send(twist.angular.z)  # first: a turning rover is not a zero command
            twist = Twist(linear=twist.linear)
        self.motion.send(twist)

    def _just_released(self):
        """True for release_zeros after a brake release. The drive waits for a zero that comes
        release_settle after it; an idle stream ended sooner, and the first push did nothing. A
        stick or key held through the release is engaged, so it still moves nothing."""
        if self._released is None:
            return False
        return self.wall_time() - self._released < self.get_parameter("release_zeros").value

    def send_arm(self, deflections, engaged=True, braking=False):
        """Publish the operator's arm intent, the deflection of each axis in [-1, 1].

        braking: the dead man is let go or the input is lost, so arm_joint_control stops harder.
        """
        if self.stop_unsent:
            deflections, engaged, braking = {}, False, True
        self.arm_jog.send(deflections, engaged, brake=braking)

    def send_stop_drive(self):
        """One zero on every drive output."""
        self.motion.stop()
        self.jog_rate.stop()

    def send_stop(self):
        """One zero on every output that was used, for leaving."""
        self.send_stop_drive()
        self.arm_jog.stop()
