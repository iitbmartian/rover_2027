"""configs/can/names.yaml holds each topic and service name of the CAN nodes once, the board topics
aside: those are boards.yaml's."""

import pytest
import yaml
from configs_values import DRIVER_FILE, MANAGER_FILE
from rover_configs import ConfigFiles

TOPICS_FILE = ConfigFiles().path("can/names.yaml")


TOPICS = yaml.safe_load(TOPICS_FILE.read_text())
# the topics of a board are defaults.topics of boards.yaml, written into the node files
BOARD_TOPICS = ("hw/{device}/health", "can/{device}/rx", "can/{device}/tx")


# the driver and manager of can1 (configs/can/buses.yaml): the nodes of can0, named after their bus
ALIASES = {"can_bus_can1": "can_bus_can0", "can_manager_can1": "can_manager_can0"}
NODES = [name for name in TOPICS if name not in ALIASES]
# node -> (package, executable, settings file, whether it reads the shared board patterns)
CPP = {
    "can_bus_can0": ("rover_can_bus", "can_bus", DRIVER_FILE, True),
    "can_manager_can0": ("rover_can_bus", "can_manager", MANAGER_FILE, False),
}

# the supervisor is C++ and reads its names from the block of its own name, which has no
# diagnostics topic
SUPERVISOR = "can_supervisor"


def names_of(node):
    return TOPICS[node]["ros__parameters"]


def is_name(key):
    return key.endswith(("_topic", "_topics", "_service"))


@pytest.mark.unit
def test_every_can_node_has_a_block_and_only_names():
    assert sorted(NODES) == sorted([*CPP, SUPERVISOR])
    assert (
        "/**" not in TOPICS
    ), "no name is shared by every node: the board topics are boards.yaml's"
    for node in NODES:
        assert all(is_name(k) for k in names_of(node)), node
        held = [key for key, name in names_of(node).items() if name in BOARD_TOPICS]
        assert not held, f"{node} holds {held}, which are in boards.yaml"


@pytest.mark.unit
def test_each_bus_has_the_names_of_can0_with_its_own_bus_name():
    for alias, node in ALIASES.items():
        assert sorted(names_of(alias)) == sorted(names_of(node)), alias
        for key, name in names_of(node).items():
            assert names_of(alias)[key] == name.replace("can0", "can1"), f"{alias}: {key}"


@pytest.mark.unit
def test_the_two_ends_of_a_name_agree():
    def pick(node, key):
        return names_of(node)[key]

    for bus in ("can0", "can1"):
        manager, driver = f"can_manager_{bus}", f"can_bus_{bus}"
        assert pick(manager, "set_boards_service") == pick(driver, "set_boards_service")
    diagnostics = {n: names_of(n)["diagnostics_topic"] for n in CPP}
    assert len(set(diagnostics.values())) == 1, diagnostics
