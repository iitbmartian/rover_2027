"""The driving rule of both keyboard front ends, so the two never disagree about what a key does."""

from geometry_msgs.msg import Twist

from rover_teleop.mapping.operator_node import OperatorNode

# +1 faster, -1 slower
SCALE_KEYS = {"+": 1, "=": 1, "-": -1, "_": -1}


class KeyboardNode(OperatorNode):
    """A front end reads its keys into (fwd, turn, boost) once per tick and calls drive().

    fwd and turn are each in [-1, 1] (forward minus back, left minus right).

    Example:
        node.drive(1.0, 0.0, False)
    """

    def __init__(self, node_name="teleop_rover", context=None):
        super().__init__(node_name, context=context)

    def mode_of_key(self, key):
        """The mode for the number keys 1, 2, ..., or None."""
        numbers = {str(i + 1): mode for i, mode in enumerate(self.profile.modes)}
        return numbers.get(key)

    def stop(self):
        """Space: stop driving and cancel a recentre sweep. The front end drops its held keys."""
        self.recentre = False

    def recentre_on(self):
        """C, jog modes only: start sweeping the aim back to zero."""
        self.recentre = True

    def drive(self, fwd, turn, boost_active):
        """Build and publish one command from a (fwd, turn, boost) snapshot."""
        if self.estop:
            self.send(Twist())
            return
        boost = self.get_parameter("boost").value if boost_active else 1.0
        gx, gy, gz = self.gains()
        engaged = bool(fwd or turn or (gz.jog and self.recentre))
        twist = Twist()
        twist.linear.x = fwd * self.full(gx, boost)
        twist.linear.y = turn * self.full(gy, boost)
        twist.angular.z = turn * self.full(gz, boost)
        if gz.jog and self.recentre:
            twist.angular.z = self._sweep_home(self.full(gz))
        self.send(twist, engaged)

    def _sweep_home(self, rate):
        # Saturates at the sweep rate while the aim is large and lands exactly on zero as it
        # closes, so it converges without hunting around straight.
        if abs(self.aim) < 0.005:
            self.recentre = False
            return 0.0
        return max(-rate, min(rate, -self.aim / self.dt))
