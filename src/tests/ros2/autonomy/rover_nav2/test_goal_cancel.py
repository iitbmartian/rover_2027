"""An e-stop cancels the goals of every navigation action."""

import pytest
from action_msgs.srv import CancelGoal
from rover_nav2.goal_cancel_node import ACTIONS, GoalCancelNode
from rover_node_kit.node.qos import LATCHED
from rover_test_utils import Probe, settle, wait_for
from std_msgs.msg import Bool

pytestmark = pytest.mark.ros


class FakeActions(Probe):
    """The cancel services of the three actions, recording what they are asked."""

    def __init__(self):
        super().__init__("fake_actions")
        self.asked = {action: [] for action in ACTIONS}
        for action in ACTIONS:
            self.create_service(
                CancelGoal,
                f"{action}/_action/cancel_goal",
                lambda request, response, a=action: self.cancel(a, request, response),
            )

    def cancel(self, action, request, response):
        self.asked[action].append(request)
        return response


def ready(node):
    return all(c.service_is_ready() for c in node.clients_by_action.values())


def counts(actions):
    return [len(v) for v in actions.asked.values()]


def test_a_stop_cancels_every_goal_and_so_does_the_release(ros):
    actions, node = FakeActions(), GoalCancelNode()
    estop = actions.create_publisher(Bool, "mobility/estop", LATCHED)
    with ros.running(actions, node):
        wait_for(lambda: ready(node) and estop.get_subscription_count() >= 2, 15, "discovery")
        estop.publish(Bool(data=False))
        settle(0.5)
        assert counts(actions) == [0, 0, 0], "nothing to cancel without a stop"
        estop.publish(Bool(data=True))
        wait_for(lambda: min(counts(actions)) >= 1, 15, "the cancel requests")
        request = actions.asked["navigate_to_pose"][0]
        assert not any(request.goal_info.goal_id.uuid)
        assert (request.goal_info.stamp.sec, request.goal_info.stamp.nanosec) == (0, 0)
        settle(0.5)
        before = counts(actions)
        estop.publish(Bool(data=False))
        wait_for(
            lambda: all(n > b for n, b in zip(counts(actions), before, strict=True)),
            15,
            "the cancel at the release",
        )


def test_a_stop_before_navigation_is_up_is_harmless(ros):
    node = GoalCancelNode()
    try:
        node.on_estop(True)
        node.on_estop(False)
        assert node.engaged is False
    finally:
        node.destroy_node()
