"""Fakes for services a node waits for at start up."""

from controller_manager_msgs.srv import SwitchController
from rclpy.node import Node


class FakeControllerManager(Node):
    """Answers /controller_manager/switch_controller with ok, so a node that needs it can start."""

    def __init__(self, **node_kwargs):
        super().__init__("fake_controller_manager", **node_kwargs)
        self.create_service(SwitchController, "/controller_manager/switch_controller", self.answer)

    def answer(self, request, response):
        response.ok = True
        return response
