"""A node that comes back when it was asked to stop, and stays down when it crashed."""

from launch.actions import RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit

DELAY = 0.5  # s between the end and the new start


class RestartableNode:
    """Starts a node so that a tool can restart it with new files: a SIGINT ends a rover node with
    exit code 0, and the launch starts it again. Any other end is a fault and stays visible: a
    node that crashed must not come back by itself and go on with a command that is still held.

    Example:
        LaunchDescription(RestartableNode.actions(lambda: Node(package="p", executable="e")))
    """

    @classmethod
    def actions(cls, make):
        """[what watches the end of the node, the node]. make() gives a new Node each time."""
        process = make()

        def ended(event, context):
            if event.returncode != 0 or context.is_shutdown:
                return None
            return [TimerAction(period=DELAY, actions=cls.actions(make))]

        watch = OnProcessExit(target_action=lambda action: action is process, on_exit=ended)
        return [RegisterEventHandler(watch), process]
