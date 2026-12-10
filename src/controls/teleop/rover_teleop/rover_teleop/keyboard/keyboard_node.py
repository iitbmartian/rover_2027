"""The command rule of both keyboard front ends, so the two never disagree about what a key does."""

from geometry_msgs.msg import Twist
from rover_node_kit.node.parameters import NodeParameters

from rover_teleop.arm.arm_context import ArmContext
from rover_teleop.arm.arm_keys import ArmKeys
from rover_teleop.mapping.operator_node import OperatorNode

# +1 faster, -1 slower
SCALE_KEYS = {"+": 1, "=": 1, "-": -1, "_": -1}
# letters that mean something else in every context, and so are no arm keys
FIXED_KEYS = ("w", "a", "s", "d", "c", "x", "q", "m")


class KeyboardNode(OperatorNode):
    """A front end reads its keys once per tick and calls command(); the rule is here.

    In the drive context fwd and turn are each in [-1, 1] (forward minus back, left minus right).

    Example:
        node.command({"w"}, boost_active=False)
        node.drive(1.0, 0.0, False)
    """

    def __init__(self, node_name="teleop_rover", profile=None, **node_kwargs):
        super().__init__(node_name, profile=profile, **node_kwargs)
        self.read_setting("boost")
        NodeParameters.guard(self, ["boost"], positive=("boost",), fixed=("boost",))
        pairs = {joint.name: self.read_setting(f"keys_{joint.name}") for joint in ArmContext.JOINTS}
        self.arm_keys = ArmKeys(pairs, reserved=FIXED_KEYS)

    def mode_of_key(self, key):
        """The mode for the number keys 1, 2, ... among the modes mobility published, or None.
        None in every context but the drive: steering modes mean nothing to the arm.
        """
        if self.active_context != self.profile.name:
            return None
        return self.modes.by_key(key)

    def stop(self):
        """Space: stop driving and cancel a recentre sweep. The front end drops its held keys."""
        self.recentre = False

    def recentre_on(self):
        """C, jog modes only: start sweeping the aim back to zero."""
        self.recentre = True

    def drop_keys(self):
        """The keys of the front end count as let go."""

    def mode_changed(self):
        """A key held under the old mode would be read under the new one: drop it."""
        self.drop_keys()

    def context_changed(self):
        """A key held for the old context must not move the new one."""
        self.drop_keys()

    def command(self, held, boost_active):
        """Build and publish one command from the lowercase keys held now."""
        if self.active_context == self.arm_profile.name:
            self.jog(self.arm_keys.deflections(held))
            return
        fwd = float(("w" in held) - ("s" in held))
        turn = float(("a" in held) - ("d" in held))
        self.drive(fwd, turn, boost_active)

    def drive(self, fwd, turn, boost_active):
        """Build and publish one drive command from a (fwd, turn, boost) snapshot."""
        if self.estop:
            self.send(Twist())
            return
        if not self.centre.passes(not (fwd or turn)):
            fwd = turn = 0.0
        boost = self.get_parameter("boost").value if boost_active else 1.0
        gx, gy, gz = self.gains()
        engaged = bool(fwd or turn or (gz.jog and self.recentre))
        twist = Twist()
        twist.linear.x = fwd * self.full(gx, boost)
        twist.linear.y = turn * self.full(gy, boost)
        twist.angular.z = self.turn_for_travel(fwd, turn * self.full(gz, boost))
        if gz.jog and self.recentre:
            twist.angular.z = self._sweep_home(self.full(gz))
        self.send(twist, engaged)

    def jog(self, deflections):
        """Build and publish one arm command from the deflection of each joint."""
        if self.estop:
            self.send_arm({})
            return
        held = any(deflections.values())
        if not self.centre.passes(not held):
            self.send_arm({}, engaged=False)
            return
        self.send_arm(deflections, engaged=held)

    def _sweep_home(self, rate):
        # Saturates at the sweep rate while the aim is large and lands exactly on zero as it
        # closes, so it converges without hunting around straight.
        if abs(self.aim) < 0.005:
            self.recentre = False
            return 0.0
        return max(-rate, min(rate, -self.aim / self.dt))
