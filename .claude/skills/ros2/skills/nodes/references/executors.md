# Executors and callback groups

An executor runs the callbacks of its nodes: subscriptions, timers, services, actions and future done-callbacks.
Messages wait in the middleware until taken. Under load the order is round-robin between sources, so arrival order
across topics is lost.

## Types

| Executor | Use |
|---|---|
| single-threaded (`spin`) | default; callbacks run one at a time |
| multi-threaded | callbacks that must run beside each other, arranged by callback groups |
| static single-threaded (C++) | lower overhead, all entities created at start |
| events executor, experimental | `rclcpp::experimental::executors::EventsExecutor`, `rclpy.experimental.EventsExecutor`; measure before adopting |

Python threads share one interpreter lock, so a multi-threaded executor helps waiting and leaves heavy computing
serial. Move heavy work to C++ or another process.

## Callback groups

| Group | Rule |
|---|---|
| mutually exclusive | one callback of the group at a time; the default group of a node is this kind |
| reentrant | callbacks may overlap, each with itself too |

Callbacks in different groups may run in parallel. A multi-threaded executor with everything in the default group
behaves like a single-threaded one.

```python
class ReportNode(Node):
    def __init__(self):
        super().__init__("report")
        self._slow = MutuallyExclusiveCallbackGroup()   # keep a reference on the node
        required = RequiredParameters(self, "config/report.yaml")  # python-node, params.py
        period = required.read("period", Parameter.Type.DOUBLE, read_only=True)  # s
        self.create_timer(period, self.report, callback_group=self._slow)

    def report(self):
        self.get_logger().info("alive")
```

```cpp
group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
rclcpp::SubscriptionOptions options;
options.callback_group = group_;
```

State touched from two groups needs a lock. Name that state in the design.

## The deadlock

A synchronous `client.call()` inside a callback waits for a reply whose done-callback is in the same mutually
exclusive group, so it never runs. No error appears. With a single-threaded executor any `call()` in a callback
hangs. Waiting on a future inside a C++ callback hangs the same way.

| Fix | When |
|---|---|
| `call_async` / `async_send_request` with a done callback | default choice |
| client in its own group (or both in a reentrant group) plus a multi-threaded executor | the code must wait in line |

Run on Jazzy: a timer calling a service froze on the first call with a shared group, and kept running with the
client in its own group.

An asynchronous call still needs a time limit: start a timer, and treat a missing reply as a failure.

```python
class ThreadedSpin:
    def __init__(self, node, threads):  # threads: a parameter
        self._executor = MultiThreadedExecutor(num_threads=threads)
        self._executor.add_node(node)

    def run(self):
        self._executor.spin()
```

## Faults

| Symptom | Check |
|---|---|
| node goes quiet after a service call | synchronous call in a callback |
| timer late or topics lag | a callback runs long; time it, then split the work |
| multi-threaded executor, still serial | all callbacks in the default group |
| action cannot be cancelled while executing | action server needs a reentrant group and a multi-threaded executor |

## Sources

- [Executors](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Executors.html)
- [Using callback groups](https://docs.ros.org/en/jazzy/How-To-Guides/Using-callback-groups.html)
- [Synchronous vs. asynchronous service clients](https://docs.ros.org/en/jazzy/How-To-Guides/Sync-Vs-Async.html)

Distilled and rewritten for rover_2027 from the ROS 2 documentation
([CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)), by Open Robotics and contributors. Changed from the
original. Checked 2026-12-07 for Jazzy.
