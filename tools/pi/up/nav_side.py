"""Goals, routes and cancels of the dashboard, sent to Nav2."""

import math
import threading

from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped

ANSWER_WAIT = 3.0  # s
MAX_POINTS = 100
NOT_RUNNING = "navigation is not running"


class NavSide:
    """Talks to Nav2 through `node`, whose callbacks another thread runs.

    Example:
        nav = NavSide(node, lock)
        nav.goal([1.5, 0.0, 0.0])  # m, m, rad on the map
    """

    def __init__(self, node, lock):
        self._node, self._lock = node, lock
        self._cancels = {
            name: node.create_client(CancelGoal, f"{name}/_action/cancel_goal")
            for name in ("follow_waypoints", "navigate_to_pose")  # the route first, or it goes on
        }
        self._actions = {}  # made with the first goal: they need the messages of Nav2

    @staticmethod
    def pose(point):
        """[x m, y m, yaw rad] as a PoseStamped on the map; ValueError when it is no such list."""
        good = isinstance(point, list) and len(point) == 3
        if not good or not all(isinstance(v, int | float) and math.isfinite(v) for v in point):
            raise ValueError("a point is x, y and yaw")
        x, y, yaw = (float(v) for v in point)
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.pose.position.x, pose.pose.position.y = x, y
        pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return pose

    def goal(self, point):
        """Drive to a point. ValueError when Nav2 refuses."""
        pose = self.pose(point)
        self._ask("NavigateToPose", "navigate_to_pose", lambda goal: setattr(goal, "pose", pose))

    def route(self, points):
        """Drive to each point in turn. ValueError when Nav2 refuses."""
        if not isinstance(points, list) or not 0 < len(points) <= MAX_POINTS:
            raise ValueError(f"a route has 1 to {MAX_POINTS} points")
        poses = [self.pose(point) for point in points]
        self._ask("FollowWaypoints", "follow_waypoints", lambda goal: setattr(goal, "poses", poses))

    def _ask(self, kind, name, fill):
        """Send a goal as an action, not on goal_pose: a Nav2 that still starts then says no,
        where a message on the topic would be lost without a word."""
        try:
            from nav2_msgs import action
            from rclpy.action import ActionClient
        except ImportError:
            raise ValueError("nav2_msgs is not installed here: run `rover setup`") from None
        kind = getattr(action, kind)
        with self._lock:
            if name not in self._actions:
                self._actions[name] = ActionClient(self._node, kind, name)
        client, goal = self._actions[name], kind.Goal()
        fill(goal)
        if not client.wait_for_server(timeout_sec=ANSWER_WAIT):
            raise ValueError(NOT_RUNNING)
        handle = self._wait(client.send_goal_async, goal)
        if handle is None or not handle.accepted:
            raise ValueError("navigation refused it: it may still be starting, try again")

    def cancel(self):
        """Cancel the route and every goal, whoever sent them. True when there was one."""
        ready = [client for client in self._cancels.values() if client.service_is_ready()]
        if not ready:
            raise ValueError(NOT_RUNNING)
        replies = [self._wait(client.call_async, CancelGoal.Request()) for client in ready]
        return any(
            r is not None and r.return_code == CancelGoal.Response.ERROR_NONE for r in replies
        )

    def _wait(self, call, request):
        answered = threading.Event()
        with self._lock:
            future = call(request)
        future.add_done_callback(lambda _: answered.set())
        return future.result() if answered.wait(ANSWER_WAIT) else None
