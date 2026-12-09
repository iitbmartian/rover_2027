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

DRIVER, MANAGER = "can_bus", "can_manager"
DRIVER_FILE = CONFIGS / "can" / "driver.yaml"
MANAGER_FILE = CONFIGS / "can" / "manager.yaml"

CONFIG = ConfigLoader(CONFIGS).load()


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
    """{parameter: value} configs/ gives `node`; {} for a node it gives nothing."""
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


def with_configs(node, values):
    """A node's settings file values with what configs/ gives it laid over them."""
    return merged(values, node_values(node))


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
        found["classes"] = found["classes"] + values["classes"]
        found["device"] = {**found["device"], **values["device"]}
        found["class"] = {**found["class"], **values["class"]}
    return found


def full(path, directions=False):
    """A copy of a node settings file with what configs/ gives its nodes laid over each block: what
    a test hands to --params-file. can_bus and can_manager get the boards of every bus, so one
    process on a test bus serves them all.

    directions: the blocks of the directions.yaml beside the file are laid over too, for a node that
    has to be told which way its motors turn (rover_actuators): the launch gives it that file."""
    path = Path(path)
    tree = yaml.safe_load(path.read_text())
    sides = yaml.safe_load((path.parent / "directions.yaml").read_text()) if directions else {}
    for node, block in tree.items():
        values = every_bus(node) if node in (DRIVER, MANAGER) else node_values(node)
        block["ros__parameters"] = merged(block["ros__parameters"], values)
        block["ros__parameters"] = merged(
            block["ros__parameters"], sides.get(node, {}).get("ros__parameters", {})
        )
    out = Path(tempfile.mkdtemp(prefix="configs_")) / path.name
    out.write_text(yaml.safe_dump(tree, sort_keys=False))
    return out
