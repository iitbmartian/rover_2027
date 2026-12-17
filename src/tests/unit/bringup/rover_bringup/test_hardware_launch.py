"""hardware.launch.py: the arguments of the hardware, and the buses of the boards chosen. The
controls (mobility.launch.py) take none of them."""

import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest
from ament_index_python.packages import get_package_share_directory

pytestmark = pytest.mark.unit

LAUNCH = Path(get_package_share_directory("rover_bringup")) / "launch" / "hardware.launch.py"


@pytest.fixture(scope="module")
def launch():
    spec = importlib.util.spec_from_file_location("hardware_launch", LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class FakeFiles:
    """Two buses, three boards."""

    def boards(self):
        board = SimpleNamespace
        return [
            board(name="fr", bus="can0"),
            board(name="fl", bus="can0"),
            board(name="wrist", bus="can1"),
        ]

    def buses(self):
        return [SimpleNamespace(name="can0"), SimpleNamespace(name="can1")]


def test_it_declares_the_arguments_of_the_hardware(launch):
    names = [name for name, _, _ in launch.HardwareLaunch._arguments()]
    assert names == ["boards", "buses", "channel", "supervisor", "respawn", "params", "overrides"]


@pytest.mark.parametrize(
    "boards,buses",
    [([], ["can0", "can1"]), (["fr"], ["can0"]), (["wrist", "fl"], ["can0", "can1"])],
)
def test_the_boards_chosen_start_their_buses_only(launch, boards, buses):
    assert launch.HardwareLaunch().buses_of(boards, FakeFiles()) == buses


def test_an_unknown_board_is_refused_with_the_known_ones(launch):
    with pytest.raises(RuntimeError, match="fl, fr, wrist"):
        launch.HardwareLaunch().buses_of(["nope"], FakeFiles())
