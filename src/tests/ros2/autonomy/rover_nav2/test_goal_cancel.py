"""An e-stop cancels the goals of every navigation action."""

import pytest
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import TwistStamped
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
    estop = actions.create_publisher(Bool, "safety/estop", LATCHED)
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


def test_a_release_sends_zeros_for_a_second_on_the_mux_input(ros):
    """The drive waits for a zero after a release and Nav2 sends none, so goal_cancel does."""
    actions, node = FakeActions(), GoalCancelNode()
    actions.listen("cmd_vel_nav", TwistStamped)
    estop = actions.create_publisher(Bool, "safety/estop", LATCHED)
    with ros.running(actions, node):
        wait_for(lambda: ready(node) and estop.get_subscription_count() >= 2, 15, "discovery")
        for _ in range(5):  # the estop node repeats its message
            estop.publish(Bool(data=True))
            settle(0.1)
        settle(0.6)
        assert actions.count("cmd_vel_nav") == 0, "no zero while stopped"
        estop.publish(Bool(data=False))
        wait_for(lambda: actions.count("cmd_vel_nav") >= 1, 15, "the zero")
        for _ in range(5):  # repeated release messages do not extend the window
            estop.publish(Bool(data=False))
            settle(0.1)
        settle(1.5)
        assert 8 <= actions.count("cmd_vel_nav") <= 14, "about 10 Hz for 1 s"
        twist = actions.messages("cmd_vel_nav")[0].twist
        assert (twist.linear.x, twist.linear.y, twist.angular.z) == (0.0, 0.0, 0.0)


def test_a_new_stop_ends_the_zeros(ros):
    actions, node = FakeActions(), GoalCancelNode()
    actions.listen("cmd_vel_nav", TwistStamped)
    estop = actions.create_publisher(Bool, "safety/estop", LATCHED)
    with ros.running(actions, node):
        wait_for(lambda: ready(node) and estop.get_subscription_count() >= 2, 15, "discovery")
        estop.publish(Bool(data=True))
        settle(0.2)
        estop.publish(Bool(data=False))
        wait_for(lambda: actions.count("cmd_vel_nav") >= 1, 15, "the zero")
        estop.publish(Bool(data=True))
        settle(0.2)
        seen = actions.count("cmd_vel_nav")
        settle(1.0)
        assert actions.count("cmd_vel_nav") == seen


def test_the_zero_topic_is_a_parameter(ros):
    from rclpy.parameter import Parameter

    actions = FakeActions()
    node = GoalCancelNode(parameter_overrides=[Parameter("zero_topic", value="renamed_nav")])
    actions.listen("renamed_nav", TwistStamped)
    estop = actions.create_publisher(Bool, "safety/estop", LATCHED)
    with ros.running(actions, node):
        wait_for(lambda: ready(node) and estop.get_subscription_count() >= 2, 15, "discovery")
        estop.publish(Bool(data=True))
        settle(0.2)
        estop.publish(Bool(data=False))
        wait_for(lambda: actions.count("renamed_nav") >= 1, 15, "the zero")


def test_a_second_stop_sends_zeros_again_only_after_its_release(ros):
    actions, node = FakeActions(), GoalCancelNode()
    actions.listen("cmd_vel_nav", TwistStamped)
    estop = actions.create_publisher(Bool, "safety/estop", LATCHED)
    with ros.running(actions, node):
        wait_for(lambda: ready(node) and estop.get_subscription_count() >= 2, 15, "discovery")
        for state in (True, False, True, False):
            estop.publish(Bool(data=state))
            settle(2.0 if state is False else 0.5)
        assert actions.count("cmd_vel_nav") >= 16, "two windows of about ten zeros"
