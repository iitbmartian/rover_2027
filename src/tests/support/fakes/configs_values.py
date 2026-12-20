"""The values configs/ gives each node, for tests that read a node's settings file: the file holds
only behaviour settings, configs/ the boards, buses and frame layouts. Read from the source tree,
as rover_configs' build would write them into share/rover_configs/ros."""

import sys
import tempfile
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[4]
CONFIGS = REPO / "configs"
if str(REPO / "src" / "config" / "rover_configs") not in sys.path:
    sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))

from rover_configs import ConfigLoader, NodeParameters  # noqa: E402
from rover_configs.plain_yaml import PlainYaml  # noqa: E402

# the blocks of driver.yaml and manager.yaml that every bus shares
DRIVER, MANAGER = "can_bus", "can_manager"
# the node name a test gives each executable (node_args): the driver and manager of the first bus
NODE_NAMES = {DRIVER: "can_bus_can0", MANAGER: "can_manager_can0"}
DRIVER_FILE = CONFIGS / "can" / "driver.yaml"
MANAGER_FILE = CONFIGS / "can" / "manager.yaml"
NAMES_FILE = CONFIGS / "can" / "names.yaml"

CONFIG = ConfigLoader(CONFIGS).load()


def node_args(role):
    """The arguments that give the executable of `role` (can_bus or can_manager) the node name its
    blocks of full() are under."""
    return ["-r", f"__node:={NODE_NAMES[role]}"]


def node_id(board):
    return CONFIG.node(board).node_id


def kind(board_class, frame):
    """The message type of a frame of a class."""
    return CONFIG.can_class(board_class).frame(frame).type


def safe_frames(at_start=True):
    """{bus id: safe bytes} of every board; at_start False: those sent only after use."""
    return {
        CONFIG.can_id(n.name, f.name): bytes(f.safe)
        for n in CONFIG.nodes
        for f in CONFIG.can_class(n.class_name).frames
        if f.safe is not None and (f.at_start is not False) == at_start
    }


def node_values(node):
    """{parameter: value} configs/ gives `node` (fr_board, can_bus_can0); {} for a node it gives
    nothing."""
    return NodeParameters(ConfigLoader(CONFIGS).load()).nodes().get(node, {})


def merged(into, more):
    """`into` with `more` laid over it, nested dicts merged; a new dict."""
    out = dict(into)
    for key, value in more.items():
        if isinstance(value, dict) and isinstance(out.get(key), dict):
            out[key] = merged(out[key], value)
        else:
            out[key] = value
    return out


def every_bus(side):
    """The driver (can_bus) or manager (can_manager) values of every bus as one: boards and classes
    of all buses together, the bus values of the first."""
    config = ConfigLoader(CONFIGS).load()
    nodes = NodeParameters(config).nodes()
    names = [b.driver if side == DRIVER else b.manager for b in config.buses]
    found = {}
    for values in (nodes[n] for n in names if n in nodes):
        if not found:
            found = merged({}, values)
            continue
        found["devices"] = found["devices"] + values["devices"]
        # a class that has boards on both buses is one class
        found["classes"] = list(dict.fromkeys([*found["classes"], *values["classes"]]))
        found["device"] = {**found["device"], **values["device"]}
        found["class"] = {**found["class"], **values["class"]}
    return found


def full(path):
    """A copy of a node settings file with what configs/ gives its nodes laid over each block: what
    a test hands to --params-file. The shared blocks can_bus and can_manager get the boards of every
    bus, so one process on a test bus serves them all, and the topic and service names of
    configs/can/names.yaml, and go under the node name that node_args gives the executable
    (NODE_NAMES)."""
    path = Path(path)
    tree = yaml.safe_load(path.read_text())
    for node, block in list(tree.items()):
        own = block["ros__parameters"]
        if node in (DRIVER, MANAGER):
            del tree[node]
            names = yaml.safe_load(NAMES_FILE.read_text())
            values = merged(own, every_bus(node))
            named = names.get(NODE_NAMES[node], {}).get("ros__parameters", {})
            tree[NODE_NAMES[node]] = {"ros__parameters": merged(values, named)}
            continue
        block["ros__parameters"] = merged(own, node_values(node))
    out = Path(tempfile.mkdtemp(prefix="configs_")) / path.name
    out.write_text(yaml.dump(tree, Dumper=PlainYaml, sort_keys=False))  # ROS refuses aliases
    return out


def renamed(path):
    """A copy of the driver or manager settings file with its block under the node name that
    node_args gives the executable, and nothing from configs/ laid over it."""
    tree = yaml.safe_load(Path(path).read_text())
    tree = {NODE_NAMES.get(node, node): block for node, block in tree.items()}
    out = Path(tempfile.mkdtemp(prefix="configs_")) / Path(path).name
    out.write_text(yaml.dump(tree, Dumper=PlainYaml, sort_keys=False))
    return out
