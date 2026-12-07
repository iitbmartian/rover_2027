"""Faked expectations and graph data for the tests of the system probes."""

from rover_test_utils.system.graph_probe import Endpoint, GraphSnapshot, Interface

RELIABLE = "reliable, volatile"
STRING = "std_msgs/msg/String"

DATA = {
    "launch": {"package": "demo", "file": "demo.launch.py", "arguments": {}},
    "packages": ["demo"],
    "timeouts": {"startup": 1.0, "settle": 1.0},
    "nodes": [{"name": "talker", "lifecycle": False}, {"name": "hearer", "lifecycle": False}],
    "topics": [
        {
            "name": "/chat",
            "type": STRING,
            "publishers": {"talker": [RELIABLE]},
            "subscribers": {"hearer": [RELIABLE]},
        }
    ],
    "outside_inputs": {},
    "services": [{"name": "/reset", "type": "t/srv/Reset", "server": "talker", "clients": []}],
    "actions": [],
    "flow": {"window": 1.0, "topics": []},
    "frames": {"broadcasters": [], "edges": [], "messages": []},
    "stop": {},
}


def endpoint(topic="/chat", node="talker", side="publishers", kind=STRING, qos=RELIABLE):
    return Endpoint(topic, node, side, kind, qos)


def snapshot(nodes=("talker", "hearer"), endpoints=None, interfaces=None):
    if endpoints is None:
        endpoints = [endpoint(), endpoint(node="hearer", side="subscribers")]
    if interfaces is None:
        interfaces = [Interface("service", "server", "/reset", "talker", "t/srv/Reset")]
    return GraphSnapshot(tuple(nodes), tuple(endpoints), tuple(interfaces))
