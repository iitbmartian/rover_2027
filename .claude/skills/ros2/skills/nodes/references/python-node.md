# Python node

Example: a battery monitor in `my_robot/battery/`. It was built and run on Jazzy (`ament_python`).

## Logic: `charge.py`

```python
"""Battery state from pack voltage."""

from dataclasses import dataclass


@dataclass(frozen=True)
class Settings:
    empty_voltage: float = 19.8  # V
    full_voltage: float = 25.2  # V
    low_fraction: float = 0.2  # 0 to 1
    timeout: float = 1.0  # s without a reading

    def __post_init__(self):
        if not self.full_voltage > self.empty_voltage:
            raise ValueError("full_voltage must be above empty_voltage")
        if not 0.0 <= self.low_fraction <= 1.0:
            raise ValueError("low_fraction must be from 0 to 1")
        if not self.timeout > 0.0:
            raise ValueError("timeout must be above 0")


@dataclass(frozen=True)
class Result:
    fraction: float
    low: bool
    reason: str


class ChargeRule:
    def __init__(self, settings):
        self._settings = settings

    @property
    def settings(self):
        return self._settings

    def assess(self, voltage, age):
        """voltage in V or None, age of it in s."""
        limits = self._settings
        if voltage is None or not 0.0 <= age <= limits.timeout:
            return Result(0.0, True, "no fresh voltage")
        span = limits.full_voltage - limits.empty_voltage
        fraction = min(1.0, max(0.0, (voltage - limits.empty_voltage) / span))
        low = fraction <= limits.low_fraction
        return Result(fraction, low, "low charge" if low else "ok")
```

## Node: `battery_monitor_node.py`

```python
"""Warns when the pack is low or its voltage stops arriving."""

import signal
from dataclasses import asdict, fields, replace

import rclpy
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, Float32

from my_robot.battery.charge import ChargeRule, Settings

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class BatteryMonitorNode(Node):
    def __init__(self):
        super().__init__("battery_monitor")
        rate = self.declare_parameter("rate", 5.0, ParameterDescriptor(read_only=True)).value
        if not rate > 0.0:
            raise ValueError(f"parameter rate must be above 0 Hz, got {rate}")
        self._rule = ChargeRule(Settings(
            **{k: self.declare_parameter(k, v).value for k, v in asdict(Settings()).items()}
        ))
        self.add_on_set_parameters_callback(self.check_parameters)
        self.add_post_set_parameters_callback(self.apply_parameters)

        self._voltage = None
        self._heard_at = None
        self._last_reason = None
        self._low_pub = self.create_publisher(Bool, "battery/low", LATCHED)
        self.create_subscription(
            Float32, "battery/voltage", self.on_voltage, qos_profile_sensor_data
        )
        self.create_timer(1.0 / rate, self.step)

    def on_voltage(self, msg):
        self._voltage = msg.data
        self._heard_at = self.get_clock().now()

    def step(self):
        age = float("inf")
        if self._heard_at is not None:
            age = (self.get_clock().now() - self._heard_at).nanoseconds * 1e-9
        result = self._rule.assess(self._voltage, age)
        if result.reason != self._last_reason:
            self._last_reason = result.reason
            self.get_logger().info(f"battery: {result.reason}")
            self._low_pub.publish(Bool(data=result.low))

    def _with(self, params):
        names = {f.name for f in fields(Settings)}
        changed = {p.name: p.value for p in params if p.name in names}
        return replace(self._rule.settings, **changed)

    def check_parameters(self, params):
        try:
            self._with(params)
        except ValueError as error:
            return SetParametersResult(successful=False, reason=str(error))
        return SetParametersResult(successful=True)

    def apply_parameters(self, params):
        self._rule = ChargeRule(self._with(params))

    def stop(self):
        """Last message before exit: with the monitor gone, the pack counts as low."""
        self._low_pub.publish(Bool(data=True))
        self.get_logger().info("stopping, battery/low set")


class NodeProcess:
    """Spins one node, and calls its stop() on SIGINT or SIGTERM while publishing still works."""

    def __init__(self, node_type):
        self._node_type = node_type

    def run(self):
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        signal.signal(signal.SIGINT, self._interrupt)
        signal.signal(signal.SIGTERM, self._interrupt)
        node = None
        try:
            node = self._node_type()
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            if node is not None:
                node.stop()
                node.destroy_node()
            rclpy.try_shutdown()

    def _interrupt(self, signum, frame):
        raise KeyboardInterrupt


def main():
    NodeProcess(BatteryMonitorNode).run()


if __name__ == "__main__":
    main()
```

## Shape

| Part | Job |
|---|---|
| `Settings` | one frozen dataclass gives the parameter names, defaults and checks |
| `ChargeRule` | the rule over one `Settings`; a parameter change builds a new one |
| `Result` | value and reason; the node logs the reason when it changes |
| `__init__` | declare, check, then wire |
| `step` | the node reads the clock, the logic gets an age in seconds |
| `stop` | the safe message, sent while the context is still valid |
| `NodeProcess`, `main` | the class runs the node, and `main` creates it and calls it |

A team repository often has a shared class for running a node, settings and QoS profiles. Use it when it covers
these.

## Shutdown

With the default `rclpy.init()`, a SIGINT shuts the context down first, and a publish in the `except` block fails
with "context is invalid". `SignalHandlerOptions.NO` plus your own handlers keeps the context alive until `stop`
has run. A node with nothing to say on exit keeps the default and catches `KeyboardInterrupt` and
`ExternalShutdownException`.

An age on the node clock stands still while `/clock` is silent under `use_sim_time`. A watchdog that protects
hardware uses `time.monotonic()` or a steady clock.

## Calling a service

```python
from rclpy.node import Node
from std_srvs.srv import Trigger


class ResetClientNode(Node):
    def __init__(self):
        super().__init__("reset_client")
        self._client = self.create_client(Trigger, "reset")

    def request_reset(self):
        if not self._client.service_is_ready():
            self.get_logger().warning("reset service is missing, try again")
            return
        self._client.call_async(Trigger.Request()).add_done_callback(self.on_reply)

    def on_reply(self, future):
        self.get_logger().info(future.result().message)
```

A service server is the same shape: `create_service` in `__init__`, with a method as its callback. Why `call()` hangs is in
[executors](executors.md).

## Action server

One goal at a time, a new goal replaces the old one. `execute` runs long, so it needs a reentrant group and a
`MultiThreadedExecutor`. The lock guards the goal handle that both threads touch.

```python
import threading
import time

import rclpy
from example_interfaces.action import Fibonacci
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node


class CounterNode(Node):
    """One goal at a time: a new goal replaces the running one."""

    def __init__(self):
        super().__init__("counter")
        self._goal = None
        self._lock = threading.Lock()  # guards _goal, shared by the action callbacks
        self._server = ActionServer(
            self, Fibonacci, "count", self.execute,
            goal_callback=self.on_goal,
            handle_accepted_callback=self.on_accepted,
            cancel_callback=self.on_cancel,
            callback_group=ReentrantCallbackGroup(),
        )

    def on_goal(self, request):
        return GoalResponse.ACCEPT if request.order > 0 else GoalResponse.REJECT

    def on_cancel(self, goal):
        return CancelResponse.ACCEPT

    def on_accepted(self, goal):
        with self._lock:
            if self._goal is not None and self._goal.is_active:
                self._goal.abort()
            self._goal = goal
        goal.execute()

    def execute(self, goal):
        feedback = Fibonacci.Feedback(sequence=[0, 1])
        for _ in range(goal.request.order):
            with self._lock:
                if not goal.is_active:
                    return Fibonacci.Result()
                if goal.is_cancel_requested:
                    goal.canceled()
                    return Fibonacci.Result()
                feedback.sequence.append(sum(feedback.sequence[-2:]))
                goal.publish_feedback(feedback)
            time.sleep(0.1)  # holds one thread of the executor
        with self._lock:
            if not goal.is_active:
                return Fibonacci.Result()
            goal.succeed()
        return Fibonacci.Result(sequence=feedback.sequence)
```

Spin it with `MultiThreadedExecutor(num_threads=4)`. `Fibonacci` is from `example_interfaces`
(`ros-jazzy-example-interfaces`). Run on Jazzy, the replaced goal ended aborted, a cancelled one canceled, and a
goal of order 0 was rejected. A motion server also commands the safe state when a goal aborts or is cancelled.

## Sources

- [Writing a simple publisher and subscriber (Python)](https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Py-Publisher-And-Subscriber.html)
- [Writing an action server and client (Python)](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Writing-an-Action-Server-Client/Py.html)

Distilled and rewritten for rover_2027 from the ROS 2 documentation
([CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)), by Open Robotics and contributors. Examples are new;
changed from the original. Checked 2026-12-07 for Jazzy.
