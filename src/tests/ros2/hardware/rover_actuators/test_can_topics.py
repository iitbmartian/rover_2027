"""The CAN nodes take their names from configs/can/names.yaml, and the topics of a board from
defaults.topics of configs/can/boards.yaml: renaming in those two files is enough."""

import os
import shutil
import signal
import tempfile
import time
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from can_boards import require_bus
from can_system import CanSystem
from configs_values import CONFIG, every_bus, node_values
from firmware_boards import FirmwareBoards
from rcl_interfaces.srv import GetParameters
from rover_configs import ConfigFiles, ConfigLoader
from rover_configs.write_parameters import ParameterWriter
from rover_msgs.msg import (
    BaseReadings,
    CanHealth,
    OdriveStatus,
    WristReadings,
)
from rover_msgs.srv import CanControl
from rover_test_utils import NodeProcess, Probe, wait_for, yaml_parameters

ACTUATION = Path(get_package_share_directory("rover_actuators"))


SENSORS = Path(get_package_share_directory("rover_sensors"))
TOPICS_FILE = ConfigFiles().path("can/names.yaml")


TOPICS = yaml.safe_load(TOPICS_FILE.read_text())


# ROS names the lifecycle services after the driver's node, so these follow it and not the file
FIXED = ("get_state_service", "change_state_service")


def board_file(package, settings, block, node, directions=False):
    """The parameter file of the board node `node`: the class block of the settings file and of
    directions.yaml given to it, with what configs/ writes for it, as the launch gives them."""
    share = Path(get_package_share_directory(package)) / "config"
    files = [share / settings] + ([share / "directions.yaml"] if directions else [])
    params = {}
    for path in files:
        params.update(yaml_parameters(path, block))
    params.update(flat(node_values(node)))
    path = Path(tempfile.mkdtemp(prefix="board_")) / f"{node}.yaml"
    path.write_text(yaml.safe_dump({node: {"ros__parameters": params}}))
    return path


def flat(tree, prefix=""):
    out = {}
    for key, value in tree.items():
        if isinstance(value, dict):
            out.update(flat(value, f"{prefix}{key}."))
        else:
            out[f"{prefix}{key}"] = value
    return out


def sensor(block, node):
    """A board node of rover_sensors: its executable is board_sensor_node."""
    file = board_file("rover_sensors", "arm.yaml", block, node)
    return ("rover_sensors", "board_sensor_node", file, node)


def actuator(block, node):
    """A board node of rover_actuators: its executable is board_actuator_node."""
    file = board_file("rover_actuators", "arm.yaml", block, node, directions=True)
    return ("rover_actuators", "board_actuator_node", file, node)


# The driver and the manager of rover_can_bus hold no names in code; their tests start them without
# one.
# block of names.yaml -> (package, executable, settings file, the node that stands for the block:
# one board of the class)
CPP = {
    "wrist_sensor": sensor("wrist_sensor", "wrist_sensor"),
    "wrist_actuator": actuator("wrist_actuator", "wrist_actuator"),
    "base_sensor": sensor("base_sensor", "base_sensor"),
    "base_actuator": actuator("base_actuator", "base_actuator"),
    "odrive_sensor": sensor("odrive_sensor", "shoulder_sensor"),
    "odrive_actuator": actuator("odrive_actuator", "shoulder_actuator"),
}


def names_of(node):
    return TOPICS[node]["ros__parameters"]


def value(v):
    assert v.type in (4, 9), "a name is a string or a list of strings"
    return v.string_value if v.type == 4 else list(v.string_array_value)


def ask(client, names, what):
    """The answer to a GetParameters call. One can be lost while the node has not yet discovered
    the new client, so it is asked again."""
    asked = []

    def answered():
        if not asked or time.monotonic() - asked[-1][0] > 3.0:
            request = GetParameters.Request(names=list(names))
            asked.append((time.monotonic(), client.call_async(request)))
        return any(f.done() for _, f in asked)

    wait_for(answered, 20.0, what)
    return next(f for _, f in asked if f.done())


@pytest.mark.ros
@pytest.mark.limit(120)
def test_the_defaults_of_the_board_nodes_are_those_of_the_file(ros, tmp_path):
    probe = Probe("names")
    with ros.running(probe):
        for block, (package, executable, settings, node) in CPP.items():
            wanted = names_of(block)
            command = [str(Path(get_package_prefix(package)) / "lib" / package / executable)]
            command += ["--ros-args", "-r", f"__node:={node}", "--params-file", str(settings)]
            with NodeProcess(command, env={"HOME": str(tmp_path)}) as process:
                client = probe.create_client(GetParameters, f"{node}/get_parameters")
                assert client.wait_for_service(timeout_sec=15.0), process.output()
                future = ask(client, wanted, f"the parameters of {node}")
                got = dict(zip(wanted, map(value, future.result().values), strict=True))
                probe.destroy_client(client)
                process.stop()
            assert got == wanted, block


def renamed(folder, prefix="moved/"):
    """A copy of the file with every name that can change moved under a prefix."""
    tree = yaml.safe_load(TOPICS_FILE.read_text())
    for block in tree.values():
        values = block["ros__parameters"]
        for key in values:
            if key not in FIXED:
                given = values[key]
                moved = isinstance(given, list)
                values[key] = [prefix + n for n in given] if moved else prefix + given
    path = folder / "names.yaml"
    path.write_text(yaml.safe_dump(tree))
    return path


def renamed_configs(folder, names, prefix="moved/"):
    """The environment of processes that see a rover_configs whose names.yaml is `names` and whose
    boards.yaml has the topics under `defaults.topics` moved under a prefix. It is a copy of the
    installed share with the node files written again from the renamed files, as the build writes
    them, put first on the ament index so that each launch file finds it."""
    prefix_folder = Path(folder) / "ament"
    share = prefix_folder / "share" / "rover_configs"
    shutil.copytree(
        get_package_share_directory("rover_configs"), share, ignore=shutil.ignore_patterns("ros")
    )
    shutil.copy(names, share / "can" / "names.yaml")
    boards = share / "can" / "boards.yaml"
    tree = yaml.safe_load(boards.read_text())
    topics = tree["defaults"]["topics"]
    tree["defaults"]["topics"] = {key: prefix + name for key, name in topics.items()}
    boards.write_text(yaml.safe_dump(tree, sort_keys=False))
    ParameterWriter(ConfigLoader(share).load(), share).write(share / "ros")
    marker = prefix_folder / "share" / "ament_index" / "resource_index" / "packages"
    marker.mkdir(parents=True)
    (marker / "rover_configs").touch()
    return {
        "AMENT_PREFIX_PATH": os.pathsep.join([str(prefix_folder), os.environ["AMENT_PREFIX_PATH"]])
    }


def board_topics():
    """The topics of the boards that boards.yaml gives by default, with their absolute names."""
    names = {
        CONFIG.topic(node.name, key) for node in CONFIG.nodes for key in ("rx", "tx", "health")
    }
    return {"/" + name for name in (*names, CONFIG.topics["diagnostics"])}


def expanded():
    """Every topic and service name the files give by default, patterns filled in."""
    boards = every_bus("can_bus")["devices"]
    out = {name.removeprefix("/") for name in board_topics()}
    for block_name, block in TOPICS.items():
        # a class block names the boards of its class only, the shared block every board
        board_class, _, side = block_name.rpartition("_")
        own = (
            [n.name for n in CONFIG.nodes_of(board_class)] if side in ("actuator", "sensor") else []
        )
        for key, name in block["ros__parameters"].items():
            if key in FIXED:
                continue
            if isinstance(name, list):
                out |= set(name)
            elif "{device}" in name:
                out |= {name.format(device=d) for d in own or boards}
            else:
                out.add(name)
    return {"/" + name for name in out}


def graph(probe):
    names = [*probe.get_topic_names_and_types(), *probe.get_service_names_and_types()]
    return {name for name, _ in names}


@pytest.mark.ros
@pytest.mark.limit(110)
def test_renaming_in_this_file_alone_moves_the_whole_chain(ros, tmp_path):
    require_bus()
    topics = renamed(tmp_path)
    moved_configs = renamed_configs(tmp_path, topics)
    probe = Probe("moved")
    probe.listen("moved/wrist_readings", WristReadings, 100)
    probe.listen("moved/base_readings", BaseReadings, 100)
    for odrive in ("shoulder", "elbow"):
        probe.listen(f"moved/hw/arm/{odrive}/odrive_status", OdriveStatus, 100)
    probe.listen("moved/can/can0/health", CanHealth, 10)
    probe.listen("moved/can/can1/health", CanHealth, 10)  # the payload bus has its own manager
    bus = CONFIG.node("wrist").bus  # the control service of the bus that holds the gated board
    control = probe.create_client(CanControl, f"moved/can/{bus}/control")
    boards = FirmwareBoards()
    home = {"HOME": str(tmp_path), **moved_configs}
    try:
        with ros.running(probe), CanSystem(topics=topics, env=home) as stack:
            for board in ("wrist", "base"):
                probe.wait_for_messages(f"moved/{board}_readings", timeout=20.0)

            # healthy needs the heartbeat replies to reach the manager on the moved rx topics
            def healthy():
                states = {}
                for topic in ("moved/can/can0/health", "moved/can/can1/health"):
                    messages = probe.messages(topic, 1)
                    states |= {b.name: b.state for b in messages[0].boards} if messages else {}
                wanted = ("wrist", "base")
                return all(states.get(n) == 1 for n in wanted)

            wait_for(healthy, 20.0, "every fake board healthy")

            def command(action):
                assert control.wait_for_service(timeout_sec=10.0)
                future = control.call_async(CanControl.Request(action=action, boards=["wrist"]))
                wait_for(future.done, 10.0, action)
                assert future.result().success, future.result().message

            command("stop")  # through the moved gate service of the driver
            command("start")

            def heard():  # discovered after the node starts
                return probe.count_subscribers("moved/wrist_commands") == 1

            wait_for(heard, 10.0, "wrist_actuator")
            assert sorted(graph(probe) & expanded()) == [], "names that did not move"
            moved = {n.replace("/", "/moved/", 1) for n in expanded()}
            wait_for(lambda: moved <= graph(probe), 10.0, "every moved name")
            assert stack.alive(), stack.output()
            stack.stop(signal.SIGINT, 20.0)
    finally:
        boards.close()
