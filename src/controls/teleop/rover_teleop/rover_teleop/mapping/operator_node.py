"""What every operator front end shares: the outputs, the stop, the mode and the speed scale.

The e-stop is owned by the estop node of rover_safety. A press here only sends a request, and the
node follows the stop topic. A teleop that starts sends nothing about it.
"""

from geometry_msgs.msg import Twist
from rclpy.node import Node
from rover_node_kit.node.parameters import NodeParameters
from rover_node_kit.safety.estop_follower import EstopFollower
from std_msgs.msg import Float64

from rover_teleop.channels.choice_channel import ChoiceChannel
from rover_teleop.channels.idle_gate import IdleGate
from rover_teleop.channels.rate_channel import RateChannel
from rover_teleop.channels.request_channel import RequestChannel
from rover_teleop.channels.twist_channel import TwistChannel
from rover_teleop.mapping.drive_context import DriveContext
from rover_teleop.shaping.speed_scale import SpeedScale


class OperatorNode(Node):
    """Base of the front ends. A subclass turns its device into calls on this.

    Example:
        class FootPedal(OperatorNode):
            def __init__(self):
                super().__init__("teleop_pedal")
    """

    def __init__(self, node_name, speed_scale=1.0, context=None):
        super().__init__(node_name)
        self.profile = context or DriveContext.make()
        self._declare(speed_scale)
        self.speed = SpeedScale(self.get_parameter("speed_scale").value)

        def name(key):
            return self.get_parameter(key).value

        self.motion = TwistChannel(self, name("cmd_topic"), name("frame_id"))
        self.jog_rate = RateChannel(self, name("jog_topic"))
        self.idle = IdleGate(name("idle_zeros"))
        self.mode_channel = ChoiceChannel(self, name("mode_topic"))
        self.create_subscription(Float64, name("aim_topic"), self._on_aim, 10)
        self.estop = False  # what the estop node says
        self.stop_request = RequestChannel(self, name("request_topic"))
        EstopFollower(self, self._apply_estop, watchdog=False, topic=name("estop_topic"))

        self.mode = self.profile.modes[0]
        self.aim = 0.0  # rad, the angle the receiver integrated from the jog output
        self.recentre = False  # sweeping the aim to zero
        self.dt = 1.0 / name("update_rate")

    def _declare(self, speed_scale):
        context = self.profile
        for key, value in context.limits.items():
            self.declare_parameter(key, value)
        self.declare_parameter("boost", 2.5)
        self.declare_parameter("hold_time", 0.4)  # s, terminal front end only
        self.declare_parameter("update_rate", 50.0)
        self.declare_parameter("speed_scale", speed_scale)  # part of full speed at start
        self.declare_parameter("speed_scale_step", 0.1)
        self.declare_parameter("idle_zeros", 5)  # zeros sent before an idle teleop goes quiet
        for key, value in context.names.items():
            self.declare_parameter(key, value)
        self.mode_map = {}
        for mode, outputs in context.mode_map.items():
            given = tuple(self.declare_parameter(f"mode_map.{mode}", list(outputs)).value)
            if len(given) != 3 or not set(given) <= {"none", *context.gains}:
                raise ValueError(f"parameter mode_map.{mode}: {given}")
            self.mode_map[mode] = given
        NodeParameters.guard(
            self,
            [*context.limits, "boost", "hold_time", "update_rate", "speed_scale"]
            + ["speed_scale_step", "idle_zeros"],
            positive=("update_rate", "speed_scale", "speed_scale_step", "idle_zeros"),
            fixed=("update_rate", "speed_scale", "idle_zeros", *context.names)
            + tuple(f"mode_map.{mode}" for mode in context.mode_map),
        )

    @property
    def scale(self):
        """The part of full speed in use."""
        return self.speed.value

    def gains(self):
        """The Gain of (linear x, linear y, angular z) in the current mode."""
        return tuple(self.profile.gain(n) for n in self.mode_map[self.mode])

    def full(self, gain, boost=1.0):
        """The command at full deflection of an output, 0 when it is off."""
        if not gain.limit:
            return 0.0
        return gain.value(self.get_parameter(gain.limit).value, self.scale, boost)

    @property
    def jogging(self):
        """True in a mode whose angular output is a rate the receiver integrates."""
        return self.gains()[2].jog

    def _on_aim(self, msg):
        self.aim = msg.data

    def toggle_estop(self):
        """X, the STOP button or the joystick button: ask for a stop, or for a release of the stop.
        The estop node decides, and this follows its answer."""
        self.stop_request.send(not self.estop)

    def _apply_estop(self, on):
        if on != self.estop:
            self.estop = on
            self.recentre = False
            self.estop_changed()

    def estop_changed(self):
        """A front end drops its held keys and shows the new state."""

    def change_scale(self, direction):
        """One step faster (+1) or slower (-1)."""
        self.speed.step(direction, self.get_parameter("speed_scale_step").value)

    def set_mode(self, name):
        """Switch mode and announce it. `name` is one of the context's modes."""
        self.mode = name
        self.recentre = False
        self.announce_mode()

    def announce_mode(self):
        """Publish the current mode."""
        self.mode_channel.send(self.mode)

    def send(self, twist, engaged=True):
        """Publish one command. engaged=False lets an idle stream of zeros end.

        In a jog mode the angular value is the rate for the jog topic, and the velocity command,
        which always means body motion, carries no turn."""
        if not self.idle.passes(engaged, twist != Twist()):
            return
        if self.jogging:
            self.jog_rate.send(twist.angular.z)  # first: a turning rover is not a zero command
            twist = Twist(linear=twist.linear)
        self.motion.send(twist)

    def send_stop(self):
        """One zero on every motion output, for leaving."""
        self.motion.stop()
        self.jog_rate.stop()
