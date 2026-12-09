class JogChannel:
    """A stamped message whose float fields are jog values: velocities, or a position to hold.

    `stop` sends zero for each field, and for a field named in `holds` the value it last had, so a
    stopped motor does not move a servo. `fixed` sets other fields of every message.

    Example:
        JogChannel(node, "wrist_commands", WristCommand, ("vel_l", "vel_r")).send((0.5, 0.0))
    """

    def __init__(self, node, topic, message, fields, holds=(), fixed=None):
        self._clock = node.get_clock()
        self._publisher = node.create_publisher(message, topic, 10)
        self._message = message
        self._fields = tuple(fields)
        self._holds = set(holds)
        self._fixed = dict(fixed or {})
        self._last = dict.fromkeys(self._fields, 0.0)

    def send(self, values):
        """One command, a value for each field in order."""
        if len(values) != len(self._fields):
            raise ValueError(f"{len(values)} values for the fields {self._fields}")
        self._last = {
            field: float(value) for field, value in zip(self._fields, values, strict=True)
        }
        msg = self._message(**self._fixed, **self._last)
        msg.header.stamp = self._clock.now().to_msg()
        self._publisher.publish(msg)

    def stop(self):
        """Every field at zero, except the held ones, which keep their value."""
        self.send([self._last[f] if f in self._holds else 0.0 for f in self._fields])
