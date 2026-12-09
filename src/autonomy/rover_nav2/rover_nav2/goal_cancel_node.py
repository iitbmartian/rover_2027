"""Cancel navigation goals on e-stop, and send the zeros the drive waits for after the release.

The drive ignores every command after a release until a zero comes (rover_drive_control), and Nav2
sends none before a goal. goal_cancel sends zeros on the parameter zero_topic, an input of
twist_mux, at zero_rate from zero_delay seconds after the release for zero_duration seconds: a zero
sooner falls inside the drive's release_settle and does not count, and a teleop command can mask
the first ones, so they repeat. A new stop ends them.
"""

from action_msgs.srv import CancelGoal
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.safety.estop_follower import EstopFollower

from rover_nav2.release_zeros import ReleaseZeros

ACTIONS = ("navigate_to_pose", "navigate_through_poses", "follow_waypoints")


class GoalCancelNode(Node):
    def __init__(self, **node_kwargs):
        super().__init__("goal_cancel", **node_kwargs)
        self.engaged = False
        actions = self.declare_parameter("actions", list(ACTIONS)).value
        zero_topic = self.declare_parameter("zero_topic", "cmd_vel_nav").value
        zero_delay = float(self.declare_parameter("zero_delay", 0.3).value)
        zero_rate = float(self.declare_parameter("zero_rate", 10.0).value)
        zero_duration = float(self.declare_parameter("zero_duration", 1.0).value)
        self.zeros = ReleaseZeros(zero_delay, zero_duration)
        self.zero_publisher = self.create_publisher(TwistStamped, zero_topic, 10)
        self.create_timer(1.0 / zero_rate, self.send_zero)
        self.clients_by_action = {
            action: self.create_client(CancelGoal, f"{action}/_action/cancel_goal")
            for action in actions
        }
        EstopFollower(self, self.on_estop, watchdog=False)

    def on_estop(self, engaged):
        # on every stop message, and once at the release for a goal sent during the stop
        if engaged or self.engaged:
            self.cancel_all()
        if engaged:
            self.zeros.cancel()
        if engaged != self.engaged:
            self.get_logger().info(
                "e-stop on, cancelling navigation goals" if engaged else "e-stop released"
            )
            if self.engaged and not engaged:
                self.zeros.schedule(self.now())
        self.engaged = engaged

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def send_zero(self):
        if self.zeros.due(self.now()):
            message = TwistStamped()
            message.header.stamp = self.get_clock().now().to_msg()
            self.zero_publisher.publish(message)

    def cancel_all(self):
        for client in self.clients_by_action.values():
            if client.service_is_ready():
                # an all zero goal id and time stamp cancels every goal
                client.call_async(CancelGoal.Request())


def main():
    NodeProcess.run(GoalCancelNode)
