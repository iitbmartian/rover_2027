"""Shared cmd_vel-driving logic for the rover's teleop frontends.

Both terminal.py (raw terminal) and window.py (Tkinter window) subclass
TeleopCore from here. Everything that is *not* specific to how a frontend reads the
keyboard lives in this one place -- the mode/aim/recentre state, the publishers and the
mobility/steer_aim subscription, and drive(), which is the exact mode-branching logic of the
keyboard front ends (terminal.py and window.py). A frontend's only job is to turn
whatever it reads (a raw terminal byte stream, or real Tk key press/release events) into
a (fwd, turn, boost) snapshot once per tick and call drive() with it, so the driving math
itself can never drift between the two.

The e-stop is owned by the estop node (estop_node.py). A press here only sends a request on
mobility/estop_request, and this class follows mobility/estop. A teleop that starts sends nothing.

fwd and turn are each in [-1, 1] (forward-minus-back, left-minus-right, as the W/A/S/D
keys give it); boost is whether the frontend considers Shift down for this tick.
"""

from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node
from rover_node_kit.node.parameters import NodeParameters
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.safety.estop_follower import EstopFollower
from rover_node_kit.values.rover_values import RoverValues
from std_msgs.msg import Bool, Float64, String

from rover_drive_control.estop_latch import ESTOP_REQUEST

# Key character -> mode name, shared so both frontends map 1/2/3/4/5 identically.
MODE_KEYS = {"1": "ackermann", "2": "crab", "3": "spot", "4": "explicit"}
# +1 faster, -1 slower
SCALE_KEYS = {"+": 1, "=": 1, "-": -1, "_": -1}
MIN_SCALE = 0.1


class TeleopCore(Node):
    def __init__(self, node_name="teleop_rover", speed_scale=1.0):
        super().__init__(node_name)
        limits = RoverValues.limits()  # rover_description/config/rover_limits.yaml
        self.declare_parameter("max_speed", limits["max_speed"])
        self.declare_parameter("max_yaw_rate", limits["max_yaw_rate"])  # rad/s, Ackermann
        self.declare_parameter("max_spin_rate", limits["max_spin_rate"])  # rad/s, spot
        self.declare_parameter("max_steer_rate", 0.2618)  # rad/s, ~15 deg/s, explicit A/D
        self.declare_parameter("boost", 2.5)
        self.declare_parameter("hold_time", 0.4)  # s, terminal frontend only
        self.declare_parameter("update_rate", 50.0)
        self.declare_parameter("speed_scale", speed_scale)  # part of full speed at start
        self.declare_parameter("speed_scale_step", 0.1)
        NodeParameters.guard(
            self,
            ["max_speed", "max_yaw_rate", "max_spin_rate", "max_steer_rate", "boost", "hold_time"]
            + ["update_rate", "speed_scale", "speed_scale_step"],
            positive=("update_rate", "speed_scale", "speed_scale_step"),
            fixed=("update_rate", "speed_scale"),
        )
        self.scale = float(self.get_parameter("speed_scale").value)
        if self.scale > 1.0:
            raise ValueError(f"parameter speed_scale must be at most 1, got {self.scale}")

        self.cmd = self.create_publisher(TwistStamped, "cmd_vel", 10)
        self.mode_pub = self.create_publisher(String, "mobility/steer_mode", LATCHED)
        self.create_subscription(Float64, "mobility/steer_aim", self._on_aim, 10)
        self.estop = False  # what the estop node says
        self.request_pub = self.create_publisher(Bool, ESTOP_REQUEST, 10)
        EstopFollower(self, self._apply_estop, watchdog=False)

        self.mode = "ackermann"
        self.aim = 0.0  # rad, echoed back by the kinematics node
        self.recentre = False  # sweeping the aim to zero (explicit)
        self.dt = 1.0 / self.get_parameter("update_rate").value

    def _on_aim(self, msg: Float64):
        self.aim = msg.data

    # -- e-stop and speed scale ------------------------------------------------------
    def toggle_estop(self):
        """X, the STOP button or the joystick button: ask for a stop, or for a release of the stop.
        The estop node decides, and this follows its answer on mobility/estop."""
        self.request_pub.publish(Bool(data=not self.estop))

    def _apply_estop(self, on):
        if on != self.estop:
            self.estop = on
            self.recentre = False
            self.estop_changed()

    def estop_changed(self):
        """A frontend drops its held keys and shows the new state."""

    def change_scale(self, direction):
        step = self.get_parameter("speed_scale_step").value
        self.scale = round(max(MIN_SCALE, min(1.0, self.scale + direction * step)), 3)

    # -- actions, called by a frontend in response to its own key handling ----------
    def set_mode(self, name):
        """Switch driving mode and announce it. `name` must already be a valid mode
        (e.g. via MODE_KEYS) -- this mirrors swerve_kinematics' own state, it does
        not validate against it."""
        self.mode = name
        self.recentre = False
        self.mode_pub.publish(String(data=self.mode))

    def stop(self):
        """Space: stop driving and cancel any recentre sweep in progress. A frontend is
        responsible for also clearing its own held-key state."""
        self.recentre = False

    def recentre_on(self):
        """C, explicit mode only: start sweeping the aim back to zero."""
        self.recentre = True

    def send(self, twist):
        """Publish on cmd_vel stamped, the type rover_drive_kinematics and Nav2 both use."""
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_footprint"
        msg.twist = twist
        self.cmd.publish(msg)

    def drive(self, fwd, turn, boost_active):
        """Build and publish one cmd_vel tick from a (fwd, turn, boost) snapshot.

        This is the entire mode branch, here so both frontends drive identically.
        explicit mode's aim readout is a rendering concern, not a driving one, so it stays with each
        frontend: call report/update your own display right after this returns.
        """
        if self.estop:
            self.send(Twist())
            return
        p = self.get_parameter
        boost = p("boost").value if boost_active else 1.0
        speed = p("max_speed").value * self.scale * boost

        t = Twist()
        if self.mode == "crab":
            t.linear.x = fwd * speed
            t.linear.y = turn * speed
        elif self.mode == "spot":
            t.angular.z = turn * p("max_spin_rate").value * self.scale * boost
        elif self.mode == "explicit":
            # A and D sweep the shared aim. Shift boosts W/S only, never the aiming rate, which
            # stays fixed so you can stop where you meant to.
            rate = p("max_steer_rate").value
            t.linear.x = fwd * speed
            if self.recentre:
                # Saturates at the sweep rate while the aim is large and lands exactly
                # on zero as it closes, so it converges without hunting around straight.
                want = -self.aim / self.dt
                t.angular.z = max(-rate, min(rate, want))
                if abs(self.aim) < 0.005:
                    t.angular.z = 0.0
                    self.recentre = False
            else:
                t.angular.z = turn * rate
        else:
            t.linear.x = fwd * speed
            t.angular.z = turn * p("max_yaw_rate").value * self.scale
        self.send(t)
