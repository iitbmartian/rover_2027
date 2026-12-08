"""Cancel every navigation goal on e-stop, so navigation does not carry on after the release."""

from action_msgs.srv import CancelGoal
from rclpy.node import Node
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.safety.estop_follower import EstopFollower

ACTIONS = ("navigate_to_pose", "navigate_through_poses", "follow_waypoints")


class GoalCancelNode(Node):
    def __init__(self, **node_kwargs):
        super().__init__("goal_cancel", **node_kwargs)
        self.engaged = False
        actions = self.declare_parameter("actions", list(ACTIONS)).value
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
        self.engaged = engaged

    def cancel_all(self):
        for client in self.clients_by_action.values():
            if client.service_is_ready():
                # an all zero goal id and time stamp cancels every goal
                client.call_async(CancelGoal.Request())


def main():
    NodeProcess.run(GoalCancelNode)
