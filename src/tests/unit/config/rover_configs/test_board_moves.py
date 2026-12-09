"""Changing only `bus:` in can/nodes.yaml moves a board, in a copy of configs/."""

import re
import shutil
import subprocess
import sys
import types
from importlib import import_module
from pathlib import Path

import pytest
import yaml

REPO = next(p for p in Path(__file__).resolve().parents if (p / "configs" / "can").is_dir())
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))

from rover_configs import ConfigLoader, LaunchFiles  # noqa: E402
from rover_configs.consistency import ConsistencyCheck  # noqa: E402
from rover_configs.write_parameters import ParameterWriter  # noqa: E402

pytestmark = pytest.mark.unit

TOPICS = REPO / "src/hardware/can_bus/rover_can/config/can_topics.yaml"
SETUP = REPO / "src/hardware/can_bus/rover_can/scripts/setup_can.sh"
BOARDS = tuple(yaml.safe_load((REPO / "configs/can/nodes.yaml").read_text())["nodes"])


def rover_cli_buses():
    """tools/commands/robot/can_buses.py, without the rest of the command line tool."""
    package = types.ModuleType("rover_cli_robot")
    package.__path__ = [str(REPO / "tools" / "commands" / "robot")]
    sys.modules[package.__name__] = package
    return import_module("rover_cli_robot.can_buses").CanBuses


def names(node):
    return yaml.safe_load(TOPICS.read_text())[node]["ros__parameters"]


class Moved:
    """A copy of configs/ with some boards on another bus."""

    def __init__(self, folder, moves):
        self.root = folder / "configs"
        shutil.copytree(REPO / "configs", self.root)
        file = self.root / "can" / "nodes.yaml"
        text = file.read_text(encoding="utf-8")
        for board, bus in moves.items():
            pattern = rf"(?m)^(  {board}: \{{node_id: \d+, bus: )\w+"
            text, found = re.subn(pattern, rf"\g<1>{bus}", text)
            assert found == 1, board
        file.write_text(text, encoding="utf-8")
        self.config = ConfigLoader(self.root).load()
        ParameterWriter(self.config).write(folder / "ros")
        self.files = LaunchFiles(self.config, folder / "ros")


@pytest.mark.parametrize(
    "moves",
    [{"wrist": "can0"}, {"fr": "can1"}, *(dict.fromkeys(BOARDS, bus) for bus in ("can0", "can1"))],
    ids=["an arm board", "a wheel board", "all on can0", "all on can1"],
)
def test_the_board_follows_its_bus_line(tmp_path, moves):
    moved = Moved(tmp_path, moves)
    assert ConsistencyCheck(moved.config).problems() == []
    where = {node.name: node.bus for node in moved.config.nodes}
    assert {board: where[board] for board in moves} == moves
    started = moved.files.buses()
    assert {bus.name for bus in started} == set(where.values())
    health = [names(bus.manager)["health_topic"] for bus in started]
    for bus in started:
        on_bus = [board for board, name in where.items() if name == bus.name]
        for node in (bus.driver, bus.manager):
            given = yaml.safe_load(Path(moved.files.node(node)).read_text())
            assert given[node]["ros__parameters"]["devices"] == on_bus
        assert names(bus.manager)["control_service"]
    # the wheel nodes hear every manager that runs, and every board node has its file
    for consumer in ("drive_actuator", "drive_sensor", "wheel_actuator"):
        assert set(health) <= set(names(consumer)["health_topics"])
    for node in ("wheel_actuator", "wheel_sensor", "wrist_actuator", "odrive_sensor"):
        assert moved.files.node(node)

    rover_can = rover_cli_buses()(moved.root, TOPICS)
    assert [r.bus for r in rover_can.requests([])] == [bus.name for bus in started]
    for board, bus in moves.items():
        (request,) = rover_can.requests([board])
        assert (request.bus, request.boards) == (bus, (board,))


@pytest.mark.skipif(shutil.which("ip") is None, reason="setup_can.sh is for Linux")
def test_setup_can_brings_up_every_bus(tmp_path):
    moved = Moved(tmp_path, {})
    command = ["bash", str(SETUP), "--dry-run", "--buses", str(moved.root / "can/buses.yaml")]
    command += ["--params", str(moved.root / "can/driver.yaml")]
    out = subprocess.run(command, capture_output=True, text=True, check=True).stdout
    for bus in moved.config.buses:
        assert f"ip link set {bus.interface} up" in out
