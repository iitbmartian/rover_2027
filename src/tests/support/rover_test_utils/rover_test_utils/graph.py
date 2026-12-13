"""Compare what running nodes really publish and subscribe with the package's contract.yaml."""

import time

import yaml
from rclpy.action.graph import get_action_server_names_and_types_by_node
from rclpy.node import NodeNameNonExistentError
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
from rover_test_utils.name_pattern import NamePattern

# Topics every node has for free, not worth listing in a contract.
IMPLICIT = {"/rosout", "/parameter_events", "/clock"}
SIDES = ("publishes", "subscribes")
PAST = {"publishes": "published", "subscribes": "subscribed"}  # for the messages
SERVED = ("services", "actions")


def load_contract(path, by=None, on=()):
    """The contract. A package with several groups of nodes marks entries with `by: <group>`:
    by=None keeps the entries without the mark, by="group" only that group's, by="all" all.
    An entry may name several groups (`by: [fr, fl]`) or every group (`by: "*"`).
    on names the options that are on, as written after `only:`: their entries are checked too."""
    with open(path) as f:
        contract = yaml.safe_load(f)
    sides = (*SIDES, *SERVED)
    for side in sides:
        for entry in contract.get(side) or []:
            if entry.get("only") in on:
                del entry["only"]
    if by == "all" or not any("by" in e for side in sides for e in contract.get(side) or []):
        return contract
    for side in sides:
        contract[side] = [e for e in contract.get(side) or [] if _marked(e.get("by"), by)]
    return contract


def _marked(mark, group):
    if mark is None or group is None:
        return mark == group
    return mark == "*" or group in (mark if isinstance(mark, list) else [mark])


def parse_qos(text):
    """'reliable, transient local, depth 1' -> a dict of reliability, durability and depth.

    'sensor data' is the profile of rclpy.qos.qos_profile_sensor_data: best effort, volatile,
    depth 5.
    """
    out = {}
    for part in (p.strip().lower() for p in text.split(",")):
        if part == "sensor data":
            out.update(
                reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE
            )
            out["depth"] = 5
        elif part == "reliable":
            out["reliability"] = ReliabilityPolicy.RELIABLE
        elif part == "best effort":
            out["reliability"] = ReliabilityPolicy.BEST_EFFORT
        elif part == "transient local":
            out["durability"] = DurabilityPolicy.TRANSIENT_LOCAL
        elif part == "volatile":
            out["durability"] = DurabilityPolicy.VOLATILE
        elif part.startswith("depth "):
            out["depth"] = int(part.split()[1])
        else:
            raise ValueError(f"unknown qos word {part!r} in {text!r}")
    return out


def _absolute(topic):
    return "/" + topic.lstrip("/")


def _matching(pattern, names):
    """The names an entry stands for: the entry itself when exact, else the matching ones."""
    if not NamePattern.is_pattern(pattern):
        return [pattern]
    found = NamePattern(pattern)
    return sorted(n for n in names if found.matches(n))


def _listed(topic, entries):
    return any(
        topic == t or (NamePattern.is_pattern(t) and NamePattern(t).matches(topic))
        for t in entries
    )


def _qos_problems(topic, wanted, info):
    got = info.qos_profile
    problems = []
    for key, value in parse_qos(wanted).items():
        if key == "depth":
            continue  # discovery does not carry the queue depth, so the graph cannot show it
        actual = getattr(got, key)
        if actual != value:
            problems.append(f"{topic}: qos {key} is {actual}, contract says {value}")
    return problems


UNKNOWN_NODE = "_NODE_NAME_UNKNOWN_"


def _endpoints(node, topic, side, node_names, count_unknown=False):
    lookup = (
        node.get_publishers_info_by_topic
        if side == "publishes"
        else node.get_subscriptions_info_by_topic
    )
    infos = lookup(topic)
    if node_names is None:
        return list(infos)
    # the graph shows the name of a node only once its description has arrived, and on a slow
    # machine an endpoint can stay without one. For a topic the contract lists it counts as the
    # nodes under test's, but it is never used to call a topic undeclared.
    names = (*node_names, UNKNOWN_NODE) if count_unknown else node_names
    return [i for i in infos if i.node_name in names]


def _check_once(node, contract, node_names):
    problems = []
    listed = {s: {_absolute(e["topic"]) for e in contract.get(s) or []} for s in SIDES}
    live = [name for name, _ in node.get_topic_names_and_types()]
    for side in SIDES:
        for entry in contract.get(side) or []:
            if "only" in entry:
                continue  # exists only with an option the test does not turn on
            topic = _absolute(entry["topic"])
            names = _matching(topic, live)
            infos = [
                i
                for n in names
                for i in _endpoints(node, n, side, node_names, count_unknown=True)
            ]
            if not infos:
                seen = [
                    (i.node_namespace, i.node_name)
                    for n in names
                    for i in _endpoints(node, n, side, None)
                ]
                matched = f", live names it matches {names}" if names != [topic] else ""
                problems.append(
                    f"{topic}: contract says it is {PAST[side]}, nothing does "
                    f"(nodes under test {node_names}, seen on the topic {seen}{matched})"
                )
                continue
            topic = topic if names == [topic] else f"{topic} (matched {names})"
            if not any(i.topic_type == entry["type"] for i in infos):
                found = sorted({i.topic_type for i in infos})
                problems.append(f"{topic}: type is {found}, contract says {entry['type']}")
            if "qos" in entry:
                if not any(not _qos_problems(topic, entry["qos"], i) for i in infos):
                    problems.extend(_qos_problems(topic, entry["qos"], infos[0]))
        if node_names:
            # a topic listed on the opposite side is an internal link between the package's nodes
            allowed = listed["publishes"] | listed["subscribes"]
            for topic in live:
                if _listed(topic, allowed) or topic in IMPLICIT or "/_action/" in topic:  # actions below
                    continue
                if _endpoints(node, topic, side, node_names):
                    problems.append(f"{topic}: {PAST[side]} by the nodes but not in the contract")
    return problems


def _served(node, kind, node_names):
    """{name: types} of the services or actions the nodes serve, all nodes without node_names."""
    found = {}
    for name, namespace in node.get_node_names_and_namespaces():
        if node_names is not None and name not in node_names:
            continue
        try:
            if kind == "services":
                listed = node.get_service_names_and_types_by_node(name, namespace)
            else:
                listed = get_action_server_names_and_types_by_node(node, name, namespace)
        except NodeNameNonExistentError:
            continue
        for served, types in listed:
            found.setdefault(served, set()).update(types)
    return found


def _served_problems(node, contract, node_names):
    problems = []
    for kind in SERVED:
        entries = [e for e in contract.get(kind) or [] if "only" not in e]
        if not entries:
            continue
        found = _served(node, kind, node_names)
        for entry in entries:
            name = _absolute(entry["name"])
            names = _matching(name, found)
            if not [n for n in names if n in found]:
                matched = f" (no live name matches {name})" if names != [name] else ""
                problems.append(f"{name}: contract lists it in {kind}, no node serves it{matched}")
                continue
            types = sorted({t for n in names for t in found[n]})
            if entry["type"] not in types:
                shown = name if names == [name] else f"{name} (matched {names})"
                problems.append(f"{shown}: type is {types}, contract says {entry['type']}")
    return problems


def contract_problems(node, contract, node_names=None, timeout=8.0):
    """Return a list of differences between the contract and the live graph, empty when they agree.

    node is any running rclpy node, used to look at the graph. node_names are the nodes under test.
    With node_names, topics the nodes use but the contract does not list are reported too.
    Services and actions of the contract must be served, with their type, by one of those nodes.
    Discovery takes a moment, so the check repeats until it is clean or timeout passes.
    """
    deadline = time.monotonic() + timeout
    while True:
        problems = _check_once(node, contract, node_names)
        problems += _served_problems(node, contract, node_names)
        if not problems or time.monotonic() >= deadline:
            return problems
        time.sleep(0.25)
