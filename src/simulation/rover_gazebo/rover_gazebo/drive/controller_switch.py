from controller_manager_msgs.srv import SwitchController


class ControllerSwitch:
    """Activates the effort controllers through controller_manager, retried once a second.

    `active` is True from the start when there is nothing to switch.

        switch = ControllerSwitch(node, wanted=True, controllers=["a"], service="cm/switch")
        if switch.active:
            ...
    """

    def __init__(self, node, wanted, controllers, service):
        self._node = node
        self._controllers = list(controllers)
        self._client = node.create_client(SwitchController, service)
        self._pending = None
        self._active = not wanted
        node.create_timer(1.0, self.attempt)

    @property
    def active(self):
        return self._active

    def attempt(self):
        """Ask for the switch unless it is done or already asked for."""
        if self._active or self._pending is not None:
            return
        if not self._client.service_is_ready():
            self._node.get_logger().info(
                "waiting for controller_manager", throttle_duration_sec=5.0
            )
            return
        request = SwitchController.Request()
        request.activate_controllers = self._controllers
        request.strictness = SwitchController.Request.STRICT  # retried until all exist
        request.activate_asap = True
        self._pending = self._client.call_async(request)
        self._pending.add_done_callback(self._answered)

    def _answered(self, future):
        self._pending = None
        result = future.result()
        if result is not None and result.ok:
            self._active = True
            self._node.get_logger().info(f"controllers active: {self._controllers}")
        else:
            self._node.get_logger().warn("controller switch failed, retrying")
