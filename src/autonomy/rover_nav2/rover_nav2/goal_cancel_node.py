"""Cancel every navigation goal on e-stop, and send the one zero the drive waits for after the release.

The drive ignores every command after a release until a zero comes (rover_drive_control), and Nav2
sends none before a goal. goal_cancel sends that zero on the parameter zero_topic, an input of
twist_mux, zero_delay seconds after the release: a zero sooner falls inside the drive's
release_settle and does not count.
"""

from action_msgs.srv import CancelGoal
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.safety.estop_follower import EstopFollower

ACTIONS = ("navigate_to_pose", "navigate_through_poses", "follow_waypoints")


class GoalCancelNode(Node):
    def __init__(self, **node_kwargs):
        super().__init__("goal_cancel", **node_kwargs)
        self.engaged = False
        actions = self.declare_parameter("actions", list(ACTIONS)).value
        zero_topic = self.declare_parameter("zero_topic", "cmd_vel_nav").value
        self.zero_delay = float(self.declare_parameter("zero_delay", 0.3).value)
        self.zero_publisher = self.create_publisher(TwistStamped, zero_topic, 10)
        self.zero_timer = None
        self.clients_by_action = {
            action: self.create_client(CancelGoal, f"{action}/_action/cancel_goal")
            for action in actions
        }
        EstopFollower(self, self.on_estop, watchdog=False)

    def on_estop(self, engaged):
        # on every stop message, and once at the release for a goal sent during the stop
        if engaged or self.engaged:
            self.cancel_all()
        if engaged != self.engaged:
            self.get_logger().info(
                "e-stop on, cancelling navigation goals" if engaged else "e-stop released"
            )
            if self.engaged and not engaged:
                self.schedule_zero()
        self.engaged = engaged

    def schedule_zero(self):
        """One zero after a release, however many stop messages came."""
        if self.zero_timer is None:
            self.zero_timer = self.create_timer(self.zero_delay, self.send_zero)

    def send_zero(self):
        self.zero_timer.cancel()
        self.destroy_timer(self.zero_timer)
        self.zero_timer = None
        if not self.engaged:  # a new stop in between keeps the gate shut anyway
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
