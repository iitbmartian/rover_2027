"""A fake neighbour: records what a node under test publishes, publishes what a test asks for."""

import time
from collections import defaultdict

from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from rclpy.parameter import Parameter

from rover_test_utils.waiting import wait_for


class Probe(Node):
    def __init__(self, name="probe", **node_kwargs):
        super().__init__(name, **node_kwargs)
        self.rx = defaultdict(list)
        self._service_clients = {}  # service name -> client; Node keeps its own list in _clients

    def listen(self, topic, msg_type, qos=10):
        self.create_subscription(
            msg_type, topic, lambda m, t=topic: self.rx[t].append((time.monotonic(), m)), qos
        )

    def every(self, period, make_msg, msg_type, topic, qos=10):
        """Publish make_msg() every period seconds. Returns the publisher."""
        pub = self.create_publisher(msg_type, topic, qos)
        self.create_timer(period, lambda: pub.publish(make_msg()))
        return pub

    def messages(self, topic, last=None):
        rows = [m for _, m in self.rx[topic]]
        return rows[-last:] if last else rows

    def data(self, topic, last=None):
        """The .data list of each recorded message (for Float64MultiArray style messages)."""
        rows = [list(m.data) for m in self.messages(topic)]
        return rows[-last:] if last else rows

    def call(self, srv_type, service, request, timeout=5.0, ask_again=None):
        """Call a service and return its response. Fails when it is not served or does not reply.

        A request sent just as its service appears can be lost. With ask_again (s) the request is
        sent again each time that long passes without an answer, until timeout: only for a request
        that may arrive twice, such as a question.
        """
        client = self._service_clients.get(service)
        if client is None:
            client = self._service_clients[service] = self.create_client(srv_type, service)
        wait_for(client.service_is_ready, timeout, f"the service {service}")
        asked = []  # every request stays open: a slow answer to an earlier one counts too
        next_at = time.monotonic()

        def answered():
            nonlocal next_at
            if time.monotonic() >= next_at:
                asked.append(client.call_async(request))
                next_at = time.monotonic() + (ask_again or float("inf"))
            return next((f for f in asked if f.done()), None)

        return wait_for(answered, timeout, f"the answer of {service}").result()

    def set_parameter_of(self, node, name, value):
        """Set a parameter of another node, as `ros2 param set`; returns its SetParametersResult."""
        item = Parameter(name, value=value).to_parameter_msg()
        request = SetParameters.Request(parameters=[item])
        return self.call(SetParameters, f"{node}/set_parameters", request).results[0]

    def count(self, topic):
        return len(self.rx[topic])

    def wait_for_messages(self, topic, n=1, timeout=10.0):
        """Block until n messages arrived on topic, then return all of them."""
        wait_for(lambda: self.count(topic) >= n, timeout, f"{n} message(s) on {topic}")
        return self.messages(topic)
