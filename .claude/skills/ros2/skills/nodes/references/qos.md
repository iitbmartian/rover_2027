# Quality of Service

## Policies

| Policy | Values |
|---|---|
| history, depth | keep last N, or keep all |
| reliability | reliable (retries) or best effort |
| durability | volatile, or transient local (publisher keeps samples for late subscribers) |
| deadline | longest expected gap between messages |
| lifespan | age at which a sample is dropped |
| liveliness, lease | automatic or manual by topic, with the time allowed between assertions |

Defaults: keep last 10, reliable, volatile. The sensor data profile is best effort with depth 5.

## Compatibility

The subscription requests, the publisher offers. Every policy must be satisfied or nothing connects.

| Offered | Requested | Connects |
|---|---|---|
| best effort | reliable | no |
| reliable | best effort | yes |
| volatile | transient local | no |
| transient local | volatile | yes, new messages only |
| no deadline, or longer than requested | a deadline | no |
| automatic liveliness | manual by topic | no |

## Profiles from YAML

Depth and every delivery setting come from the parameter file, as [names](names.md) shows. The node builds the
profile with `RequiredParameters.qos` ([python-node](python-node.md#required-parameters-paramspy)), or the `qos`
method in [cpp-node](cpp-node.md). Publisher and subscriber read compatible values.

## Events

```python
from rclpy.event_handler import SubscriptionEventCallbacks
from rclpy.node import Node


class ReadingNode(Node):
    def __init__(self, profile):
        super().__init__("reading")
        events = SubscriptionEventCallbacks(incompatible_qos=self.on_mismatch)
        self.create_subscription(Float32, "sensor_reading", self.on_reading, profile, event_callbacks=events)

    def on_reading(self, msg):
        self.get_logger().debug(f"reading {msg.data}")

    def on_mismatch(self, info):
        self.get_logger().error(f"QoS mismatch: {info.last_policy_kind}")
```

In C++ set `options.event_callbacks.incompatible_qos_callback` on `rclcpp::SubscriptionOptions`. Publishers have
`PublisherEventCallbacks`. Events also exist for missed deadlines, liveliness, and matched or unmatched endpoints.
A deadline event helps diagnosis. A safety timeout stays a timer in the receiver, which also covers a publisher
that never appeared.

## Faults

```bash
ros2 topic info -v /sensor_reading                                   # QoS of every endpoint
ros2 topic echo /state --qos-durability transient_local --qos-reliability reliable
ros2 topic echo /sensor_reading --qos-reliability best_effort
```

| Symptom | Check |
|---|---|
| both ends listed, no messages | the compatibility table against `info -v` |
| late starter misses the state | both ends transient local |
| large messages vanish on Wi-Fi | [ros2:debug](../../debug/SKILL.md) |

## Sources

- [Quality of Service settings](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Quality-of-Service-Settings.html)

Distilled and rewritten for rover_2027 from the ROS 2 documentation
([CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)), by Open Robotics and contributors. Changed from the
original. Checked 2026-12-07 for Jazzy.
