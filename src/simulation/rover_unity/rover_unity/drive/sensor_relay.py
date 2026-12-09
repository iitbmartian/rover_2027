import math

from rover_node_kit.node.parameters import NodeParameters


class SensorRelay:
    """Republishes Unity's own sensors under the rover's names, dropping values that are not finite.

    With `restamp` a message gets the ROS time, like the joint states: Unity's stamps are its
    physics time and it sends no clock.

        SensorRelay(node, restamp=True).add(Imu, "imu", "unity/imu", "imu/data",
                                            ("angular_velocity",))
    """

    def __init__(self, node, restamp):
        self._node = node
        self._restamp = restamp

    def add(self, kind, name, source, target, checked):
        """Relay `source` to `target`; the parameters <name>_topic_in and _out rename them."""
        node = self._node
        source = NodeParameters.read(node, f"{name}_topic_in", source)
        target = NodeParameters.read(node, f"{name}_topic_out", target)
        publisher = node.create_publisher(kind, target, 50)

        def forward(msg):
            if not all(self.finite(getattr(msg, field)) for field in checked):
                node.get_logger().warn(
                    f"{source}: dropped a value that is not finite", throttle_duration_sec=5.0
                )
                return
            if self._restamp:
                msg.header.stamp = node.get_clock().now().to_msg()
            publisher.publish(msg)

        node.create_subscription(kind, source, forward, 50)

    @classmethod
    def finite(cls, value):
        """Whether every float in a message part (nested messages and arrays) is finite."""
        if isinstance(value, float):
            return math.isfinite(value)
        if hasattr(value, "get_fields_and_field_types"):
            return all(cls.finite(getattr(value, f)) for f in value.get_fields_and_field_types())
        if hasattr(value, "__len__") and not isinstance(value, str):
            return all(cls.finite(float(v)) for v in value)
        return True
