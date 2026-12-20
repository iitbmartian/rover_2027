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
    assert names == [
        "boards",
        "buses",
        "channel",
        "supervisor",
        "respawn",
        "params",
        "overrides",
        "joints_params",
        "names",
    ]


@pytest.mark.parametrize(
    "boards,buses",
    [([], ["can0", "can1"]), (["fr"], ["can0"]), (["wrist", "fl"], ["can0", "can1"])],
)
def test_the_boards_chosen_start_their_buses_only(launch, boards, buses):
    assert launch.HardwareLaunch().buses_of(boards, FakeFiles()) == buses


def joints(launch, boards, **given):
    """The arguments joints.launch.py gets for these boards, None when it is not started."""
    values = {"joints_params": "", "names": "", **given}
    found = launch.HardwareLaunch._joints(boards, values.__getitem__)
    return dict(found[0].launch_arguments) if found else None


@pytest.mark.parametrize("boards", [[], ["fr"], ["wrist", "bl"]])
def test_the_joints_of_the_hardware_run_with_the_wheel_boards(launch, boards):
    # every argument is given, also when empty: this file's own params, the boards' files, would
    # reach it otherwise
    assert joints(launch, boards) == {
        "domain": "hardware",
        "params": "",
        "names": "",
        "use_sim_time": "auto",
        "model_arguments": "",
        "model_joint_states": "",
    }
    assert joints(launch, boards, joints_params="/a.yaml")["params"] == "/a.yaml"


def test_the_arm_boards_alone_start_no_wheel_joints(launch):
    assert joints(launch, ["wrist", "base"]) is None


@pytest.mark.parametrize(
    "boards, starts", (([], True), (["elbow"], True), (["shoulder", "fr"], True), (["fr"], False))
)
def test_the_arm_joints_run_with_the_shoulder_or_the_elbow(launch, boards, starts):
    values = {"joints_params": "/a.yaml", "names": ""}
    found = launch.HardwareLaunch._arm_joints(boards, values.__getitem__)
    assert bool(found) is starts
    if starts:
        assert dict(found[0].launch_arguments)["params"] == "/a.yaml"


def test_an_unknown_board_is_refused_with_the_known_ones(launch):
    with pytest.raises(RuntimeError, match="fl, fr, wrist"):
        launch.HardwareLaunch().buses_of(["nope"], FakeFiles())
