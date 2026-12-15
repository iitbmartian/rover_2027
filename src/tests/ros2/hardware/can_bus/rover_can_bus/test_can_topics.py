"""The CAN nodes take their names from configs/can/names.yaml: renaming there is enough."""

import signal

import pytest
import yaml
from can_boards import require_bus
from can_stack import CanStack
from configs_values import every_bus
from firmware_boards import FirmwareBoards
from rover_configs import ConfigFiles
from rover_msgs.msg import CanHealth
from rover_msgs.srv import CanControl
from rover_test_utils import Probe, wait_for

TOPICS_FILE = ConfigFiles().path("can/names.yaml")


TOPICS = yaml.safe_load(TOPICS_FILE.read_text())
SHARED = TOPICS["/**"]["ros__parameters"]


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


def expanded():
    """Every topic and service name the file gives by default, patterns filled in."""
    boards = every_bus("can_bus")["devices"]
    out = set()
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
    probe = Probe("moved")
    probe.listen("moved/can/can0/health", CanHealth, 10)
    probe.listen("moved/can/can1/health", CanHealth, 10)  # the payload bus has its own manager
    control = probe.create_client(CanControl, "moved/can/can0/control")
    boards = FirmwareBoards()
    home = {"HOME": str(tmp_path)}
    try:
        with ros.running(probe), CanStack(topics=topics, env=home) as stack:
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

            assert sorted(graph(probe) & expanded()) == [], "names that did not move"
            moved = {n.replace("/", "/moved/", 1) for n in expanded()}
            wait_for(lambda: moved <= graph(probe), 10.0, "every moved name")
            assert stack.alive(), stack.output()
            stack.stop(signal.SIGINT, 20.0)
    finally:
        boards.close()
