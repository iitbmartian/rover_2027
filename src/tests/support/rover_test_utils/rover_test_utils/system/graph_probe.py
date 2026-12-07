"""Compare the live graph of a launched system with its expectations."""

from collections import Counter
from dataclasses import dataclass

from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from rclpy.action.graph import (
    get_action_client_names_and_types_by_node,
    get_action_server_names_and_types_by_node,
)
from rclpy.node import NodeNameNonExistentError
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy

from rover_test_utils.graph import IMPLICIT, parse_qos
from rover_test_utils.waiting import wait_for

SIDES = ("publishers", "subscribers")
VERBS = {"publishers": "publishes", "subscribers": "subscribes"}
INFINITIVES = {"publishers": "publish", "subscribers": "subscribe"}
KINDS = {"service": "services", "action": "actions"}
# services every node has: not part of a system's wiring
BUILT_IN = (
    "/describe_parameters",
    "/get_parameter_types",
    "/get_parameters",
    "/list_parameters",
    "/set_parameters",
    "/set_parameters_atomically",
    "/get_type_description",
    "/get_available_states",
    "/get_available_transitions",
    "/get_transition_graph",
)
LAUNCH_NODE = "launch_ros_"  # the node ros2 launch itself uses to load components


@dataclass(frozen=True)
class Endpoint:
    topic: str
    node: str
    side: str  # publishers or subscribers
    type: str
    qos: str  # "reliable, volatile"


@dataclass(frozen=True)
class Interface:
    kind: str  # service or action
    role: str  # server or client
    name: str
    node: str
    type: str


@dataclass(frozen=True)
class GraphSnapshot:
    nodes: tuple  # names, one per node, so a name used twice appears twice
    endpoints: tuple
    interfaces: tuple


def can_connect(published, subscribed):
    pub, sub = parse_qos(published), parse_qos(subscribed)
    if sub["reliability"] == ReliabilityPolicy.RELIABLE != pub["reliability"]:
        return False
    return not (sub["durability"] == DurabilityPolicy.TRANSIENT_LOCAL != pub["durability"])


class Wiring:
    """The differences between one snapshot and the expectations."""

    def __init__(self, expected, snapshot):
        self._expected = expected
        self._graph = snapshot
        self._names = {n.name for n in expected.nodes}

    def node_problems(self):
        seen = Counter(self._graph.nodes)
        found = [f"{n}: not in the graph" for n in sorted(self._names - set(seen))]
        found += [f"{n}: not expected in the graph" for n in sorted(set(seen) - self._names)]
        found += [f"{n}: {c} nodes with this name" for n, c in sorted(seen.items()) if c > 1]
        return found

    def problems(self):
        return [
            *self._expected_topics(),
            *self._unexpected_topics(),
            *self._unfed_topics(),
            *self._served(),
        ]

    def _ends(self, topic, side, node=None):
        return [
            e
            for e in self._graph.endpoints
            if e.topic == topic and e.side == side and node in (None, e.node)
        ]

    def _expected_topics(self):
        for topic in self._expected.topics:
            for side in SIDES:
                for node, qos in getattr(topic, side).items():
                    yield from self._endpoint_problems(topic, side, node, qos)
            for out in self._ends(topic.name, "publishers"):
                for node in topic.subscribers:
                    heard = self._ends(topic.name, "subscribers", node)
                    if heard and not any(can_connect(out.qos, e.qos) for e in heard):
                        yield f"{topic.name}: {out.node} cannot reach {node}"

    def _endpoint_problems(self, topic, side, node, qos):
        found = self._ends(topic.name, side, node)
        if not found:
            yield f"{topic.name}: {node} does not {INFINITIVES[side]} it"
            return
        types = sorted({e.type for e in found})
        if types != [topic.type]:
            yield f"{topic.name}: {node} uses type {types}, expected {topic.type}"
        seen = sorted(e.qos for e in found)
        if seen != sorted(qos):
            yield f"{topic.name}: {node} {VERBS[side]} with qos {seen}, expected {sorted(qos)}"

    def _unexpected_topics(self):
        listed = {t.name: t for t in self._expected.topics}
        for end in sorted(set(self._graph.endpoints), key=str):
            topic = listed.get(end.topic)
            if topic is None or end.node not in getattr(topic, end.side):
                yield f"{end.topic}: {end.node} {VERBS[end.side]} it, not expected"

    def _unfed_topics(self):
        outside = set(self._expected.outside_inputs)
        for topic in sorted({e.topic for e in self._graph.endpoints}):
            published = self._ends(topic, "publishers")
            heard = sorted({e.node for e in self._ends(topic, "subscribers")})
            if heard and not published and topic not in outside:
                yield f"{topic}: {', '.join(heard)} subscribes and nothing publishes it"
        for topic in sorted(outside):
            if self._ends(topic, "publishers"):
                yield f"{topic}: published inside the system, remove it from outside_inputs"

    def _served(self):
        graph = self._graph.interfaces
        servers = {(i.kind, i.name) for i in graph if i.role == "server"}
        for i in graph:
            if i.role == "client" and (i.kind, i.name) not in servers:
                yield f"{i.name}: {i.node} calls an {i.kind} that nothing serves".replace(
                    "an service", "a service"
                )
        for kind, section in KINDS.items():
            listed = getattr(self._expected, section)
            for entry in listed:
                ends = [("server", entry.server)] + [("client", c) for c in entry.clients]
                for role, node in ends:
                    wanted = Interface(kind, role, entry.name, node, entry.type)
                    if wanted not in graph:
                        verb = "serves" if role == "server" else "calls"
                        yield f"{entry.name}: {node} {verb} no {kind} of type {entry.type}"
            known = {("server", e.name, e.server) for e in listed}
            known |= {("client", e.name, c) for e in listed for c in e.clients}
            for i in graph:
                if i.kind == kind and (i.role, i.name, i.node) not in known:
                    yield f"{i.name}: {i.node} is an unexpected {kind} {i.role}"


def _qos_text(profile):
    reliability = profile.reliability.name.lower().replace("_", " ")
    durability = profile.durability.name.lower().replace("_", " ")
    return f"{reliability}, {durability}"


class GraphProbe:
    """Reads the graph through an observer node, leaving the observer itself out.

    Services of ros2 launch's own node and the ones every ROS node has are left out too.
    """

    def __init__(self, node, expected):
        self._node = node
        self._expected = expected

    def _hidden(self, name):
        return name == self._node.get_name() or name.startswith((LAUNCH_NODE, "_"))

    def snapshot(self):
        found = self._node.get_node_names_and_namespaces()
        nodes = [(n, ns) for n, ns in found if not self._hidden(n)]
        interfaces = []
        for name, namespace in sorted(set(nodes)):
            try:
                interfaces += self._interfaces(name, namespace)
            except NodeNameNonExistentError:
                continue  # it left between the two calls, the next look shows that
        return GraphSnapshot(
            tuple(n for n, _ in nodes), tuple(self._endpoints()), tuple(interfaces)
        )

    def _endpoints(self):
        lookups = {
            "publishers": self._node.get_publishers_info_by_topic,
            "subscribers": self._node.get_subscriptions_info_by_topic,
        }
        for topic, _ in self._node.get_topic_names_and_types():
            if topic in IMPLICIT or "/_action/" in topic:
                continue
            for side, lookup in lookups.items():
                for info in lookup(topic):
                    if not self._hidden(info.node_name):
                        qos = _qos_text(info.qos_profile)
                        yield Endpoint(topic, info.node_name, side, info.topic_type, qos)

    def _interfaces(self, name, namespace):
        node = self._node
        lookups = (
            ("service", "server", node.get_service_names_and_types_by_node),
            ("service", "client", node.get_client_names_and_types_by_node),
            ("action", "server", lambda *a: get_action_server_names_and_types_by_node(node, *a)),
            ("action", "client", lambda *a: get_action_client_names_and_types_by_node(node, *a)),
        )
        for kind, role, lookup in lookups:
            for service, types in lookup(name, namespace):
                if "/_action/" in service or service.endswith(BUILT_IN):
                    continue
                for type_name in types:
                    yield Interface(kind, role, service, name, type_name)

    def node_problems(self):
        return self._until_clean(lambda wiring: wiring.node_problems())

    def wiring_problems(self):
        return self._until_clean(lambda wiring: wiring.problems())

    def _until_clean(self, judge):
        """Discovery takes a while: look until nothing is wrong or the time is up."""
        found = []

        def clean():
            found[:] = judge(Wiring(self._expected, self.snapshot()))
            return not found

        try:
            wait_for(clean, self._expected.timeouts.startup, "the graph", interval=0.5)
        except AssertionError:
            pass
        return found

    def lifecycle_problems(self):
        found = []
        for spec in (n for n in self._expected.nodes if n.lifecycle):
            client = self._node.create_client(GetState, f"/{spec.name}/get_state")
            state = []

            def active(client=client, state=state):
                if not client.service_is_ready():
                    return False
                future = client.call_async(GetState.Request())
                wait_for(future.done, self._expected.timeouts.settle, "get_state")
                state[:] = [future.result().current_state]
                return state[0].id == State.PRIMARY_STATE_ACTIVE

            try:
                wait_for(active, self._expected.timeouts.startup, spec.name, interval=0.2)
            except AssertionError:
                label = state[0].label if state else "not answering"
                found.append(f"{spec.name}: lifecycle state is {label}, expected active")
        return found
