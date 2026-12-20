"""The CAN nodes take their names from configs/can/names.yaml, and the topics of a board from
defaults.topics of configs/can/boards.yaml: renaming in those two files is enough."""

import os
import shutil
import signal
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from can_boards import require_bus
from can_stack import CanStack
from configs_values import CONFIG, every_bus
from firmware_boards import FirmwareBoards
from rover_configs import ConfigFiles, ConfigLoader
from rover_configs.write_parameters import ParameterWriter
from rover_msgs.msg import CanHealth
from rover_msgs.srv import CanControl
from rover_test_utils import Probe, wait_for

TOPICS_FILE = ConfigFiles().path("can/names.yaml")


TOPICS = yaml.safe_load(TOPICS_FILE.read_text())


# ROS names the lifecycle services after the driver's node, so these follow it and not the file
FIXED = ("get_state_service", "change_state_service")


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
    for block in TOPICS.values():
        for key, name in block["ros__parameters"].items():
            if key in FIXED:
                continue
            if isinstance(name, list):
                out |= set(name)
            elif "{device}" in name:
                out |= {name.format(device=d) for d in boards}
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
    probe.listen("moved/can/can0/health", CanHealth, 10)
    probe.listen("moved/can/can1/health", CanHealth, 10)  # the payload bus has its own manager
    bus = CONFIG.node("wrist").bus  # the control service of the bus that holds the gated board
    control = probe.create_client(CanControl, f"moved/can/{bus}/control")
    boards = FirmwareBoards()
    home = {"HOME": str(tmp_path), **moved_configs}
    try:
        with ros.running(probe), CanStack(topics=topics, env=home) as stack:
            # healthy needs the heartbeat replies to reach the manager on the moved rx topics
            def healthy():
                states = {}
                for topic in ("moved/can/can0/health", "moved/can/can1/health"):
                    messages = probe.messages(topic, 1)
                    states |= {b.name: b.state for b in messages[0].boards} if messages else {}
                wanted = ("wrist", "base", "gripper")
                return all(states.get(n) == 1 for n in wanted)

            wait_for(healthy, 20.0, "every fake board healthy")

            def answer(action):
                assert control.wait_for_service(timeout_sec=10.0)
                future = control.call_async(CanControl.Request(action=action, boards=["wrist"]))
                wait_for(future.done, 10.0, action)
                return future.result()

            def command(action):
                # the manager may hear the boards before it has found the driver's gate service
                def reached():
                    found = answer(action)
                    return None if "set_boards is not available" in found.message else found

                found = wait_for(reached, 20.0, f"the manager to find set_boards for {action}", 0.2)
                assert found.success, found.message

            command("stop")  # through the moved gate service of the driver
            command("start")

            assert sorted(graph(probe) & expanded()) == [], "names that did not move"
            moved = {n.replace("/", "/moved/", 1) for n in expanded()}
            wait_for(lambda: moved <= graph(probe), 10.0, "every moved name")
            assert stack.alive(), stack.output()
            stack.stop(signal.SIGINT, 20.0)
    finally:
        boards.close()
