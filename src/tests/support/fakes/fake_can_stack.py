"""Fake drivers and managers of the CAN buses, for the tests of can_supervisor.

A FakeCanDriver serves the lifecycle services of a driver and keeps the state itself. A
FakeCanManager publishes a CanHealth, serves CanControl and acts on its driver as the real manager
does: stop deactivates it, start configures and activates it. Both are named and wired from
configs/ and the CAN topic names file, so the supervisor under test runs with its real settings.
"""

from builtin_interfaces.msg import Time
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rover_msgs.msg import BoardHealth, CanHealth
from rover_msgs.srv import CanControl

LATCHED = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
)
# transition id -> (state it starts from, state it leads to)
STEPS = {
    Transition.TRANSITION_CONFIGURE: ("unconfigured", "inactive"),
    Transition.TRANSITION_ACTIVATE: ("inactive", "active"),
    Transition.TRANSITION_DEACTIVATE: ("active", "inactive"),
}


class FakeCanDriver(Node):
    """A driver that is only a lifecycle state: unconfigured, inactive or active.

    Example:
        driver = FakeCanDriver("can_bus_can0")
        driver.state          # 'unconfigured'; `steps` lists the transitions asked of it
    """

    def __init__(self, name, state="unconfigured", refuse=(), events=None):
        super().__init__(name)
        self.state = state
        self.events = [] if events is None else events  # (name, transition id), shared
        self.steps = []  # transition ids, in the order asked
        self.refuse = set(refuse)  # transition ids that fail
        self.create_service(GetState, "~/get_state", self._get_state)
        self.create_service(ChangeState, "~/change_state", self._change_state)

    def _get_state(self, request, response):
        response.current_state.label = self.state
        return response

    def _change_state(self, request, response):
        step = request.transition.id
        self.steps.append(step)
        self.events.append((self.get_name(), step))
        start, end = STEPS.get(step, (None, None))
        response.success = step not in self.refuse and self.state == start
        if response.success:
            self.state = end
        return response


class FakeCanManager(Node):
    """A manager that publishes the health of its boards and serves CanControl for its driver.

    boards: {name: (state, seconds in it)} with states of BoardHealth. It answers every command with
    success unless `fail` is set, and keeps the commands in `commands` as (action, boards).

    Example:
        manager = FakeCanManager(watch, driver, {"fr": (BoardHealth.HEALTHY, 10.0)})
        manager.boards["fr"] = (BoardHealth.LOST, 3.0)   # the next report says fr is lost
    """

    def __init__(self, watch, driver, boards):
        super().__init__(watch.manager)
        self.driver = driver
        self.boards = dict(boards)
        self.commands = []
        self.fail = False
        self._health = self.create_publisher(CanHealth, watch.health_topic, LATCHED)
        self.create_service(CanControl, watch.control_service, self._control)
        self.create_timer(0.2, self._publish)

    def _publish(self):
        now = self.get_clock().now()
        message = CanHealth(connected=True, bus_state="ok", bus_load=0.1)
        message.header.stamp = now.to_msg()
        message.driver_alive = self.driver.state == "active"
        message.driver_status = "ok" if message.driver_alive else "no diagnostics from the driver"
        for name, (state, seconds) in self.boards.items():
            since = Time()
            since.sec, since.nanosec = divmod(max(0, now.nanoseconds - int(seconds * 1e9)), 10**9)
            message.boards.append(
                BoardHealth(name=name, node_id=1, state=state, since=since, last_age=0.01)
            )
        self._health.publish(message)

    def _control(self, request, response):
        self.commands.append((request.action, tuple(request.boards)))
        response.success = not self.fail
        response.message = f"{request.action} failed" if self.fail else f"{request.action} done"
        if response.success and not request.boards:
            self._act(request.action)
        return response

    def _act(self, action):
        if action in ("stop", "restart") and self.driver.state == "active":
            self.driver.state = "inactive"
        if action in ("start", "restart"):
            self.driver.state = "active"
