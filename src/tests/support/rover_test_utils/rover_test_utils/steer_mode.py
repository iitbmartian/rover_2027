"""Change the steering mode the way a front end does: through mobility/set_steer_mode."""

import os

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rover_msgs.msg import SteerModeRoles, SteerModes
from rover_msgs.srv import SetSteerMode
from std_msgs.msg import String


class SteerModeCall:
    """Asks swerve_kinematics for a mode and waits for the answer. A refusal is an error.

    A script that blocks between its own spins: SteerModeCall(node).set("crab").
    Code that runs inside a callback of a spinning node: call.ask("crab"), which does not wait and
    logs a refusal.
    """

    def __init__(self, node, service="mobility/set_steer_mode"):
        self._node = node
        self._service = service
        self._client = node.create_client(SetSteerMode, service)

    def ask(self, mode):
        """Send the request without waiting. A refusal or a missing service is logged."""
        log = self._node.get_logger()
        if not self._client.service_is_ready():
            log.warn(f"{self._service} is not available, steer mode {mode} not sent")
            return
        future = self._client.call_async(SetSteerMode.Request(mode=mode))
        future.add_done_callback(
            lambda done: None
            if done.result().success
            else log.warn(f"steer mode {mode} refused: {done.result().message}")
        )

    def set(self, mode, timeout=10.0):
        """Blocks, spinning the node, until the answer comes. RuntimeError for a refusal or none."""
        if not self._client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f"{self._service} is not available")
        future = self._client.call_async(SetSteerMode.Request(mode=mode))
        rclpy.spin_until_future_complete(self._node, future, timeout_sec=timeout)
        if not future.done():
            raise RuntimeError(f"no answer from {self._service} for {mode}")
        answer = future.result()
        if not answer.success:
            raise RuntimeError(f"steer mode {mode} refused: {answer.message}")


class OfferedModes:
    """The modes of the real config/steering.yaml, as mobility would publish them, so a teleop test
    needs no mobility node and defines no mode of its own.

    Example:
        OfferedModes.teach(node, "crab")
    """

    @staticmethod
    def message():
        """The SteerModes message for the modes of steering.yaml."""
        share = get_package_share_directory("rover_drive_control")
        with open(os.path.join(share, "config", "steering.yaml"), encoding="utf-8") as file:
            settings = yaml.safe_load(file)["swerve_kinematics"]["ros__parameters"]
        rows = [
            SteerModeRoles(name=m, linear_x=r[0], linear_y=r[1], angular_z=r[2])
            for m, r in ((m, settings["mode_map"][m]) for m in settings["modes"])
        ]
        return SteerModes(modes=rows)

    @staticmethod
    def teach(node, mode):
        """Hand an operator node the list and the mode in use, as its subscriptions would."""
        node.on_modes(OfferedModes.message())
        node.on_mode(String(data=mode))
