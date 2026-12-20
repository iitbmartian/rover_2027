"""boards.launch.py starts the nodes of the boards named and no other, refuses an unknown board
with the known ones, gives every node the overrides last, and its nodes match contract.yaml."""

from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from board_node_files import parameter_file
from rcl_interfaces.srv import GetParameters
from rover_test_utils import NodeProcess, Probe, contract_problems, load_contract, wait_for

pytestmark = pytest.mark.rostest

SHARE = Path(get_package_share_directory("rover_can_boards"))
LAUNCH = ["ros2", "launch", "rover_can_boards", "boards.launch.py"]


def running(probe):
    return {name for name, _ in probe.get_node_names_and_namespaces()}


@pytest.mark.limit(90)
def test_boards_starts_only_the_nodes_of_the_boards_named_and_they_match_the_contract(
    ros, tmp_path
):
    files = ",".join(parameter_file(board, tmp_path) for board in ("fr", "wrist"))
    launch = NodeProcess([*LAUNCH, "boards:=fr,wrist", f"params:={files}", "respawn:=false"])
    probe = Probe("boards_launch_probe")
    try:
        with ros.running(probe):
            wait_for(lambda: {"fr_board", "wrist_board"} <= running(probe), 30, "the nodes")
            assert not running(probe) & {"fl_board", "shoulder_board"}
            contract = load_contract(SHARE / "contract.yaml", on=("fr", "wrist"))
            assert (
                contract_problems(
                    probe,
                    contract,
                    ["fr_board", "wrist_board", "fr_command_mux", "wrist_command_mux"],
                )
                == []
            )
    finally:
        launch.stop()


@pytest.mark.limit(60)
def test_an_unknown_board_stops_the_launch_and_the_known_ones_are_named():
    launch = NodeProcess([*LAUNCH, "boards:=nobody"])
    try:
        assert launch.wait_exit(30.0) not in (None, 0), launch.output()
        assert "not a board: nobody" in launch.output()
        assert "fr" in launch.output()
    finally:
        launch.stop()


@pytest.mark.limit(90)
def test_the_overrides_reach_every_node_and_win(ros, tmp_path):
    boards = ("fr", "wrist")
    files = ",".join(parameter_file(board, tmp_path) for board in boards)
    overrides = tmp_path / "overrides.yaml"
    overrides.write_text(
        yaml.safe_dump({f"{b}_board": {"ros__parameters": {"health_period": 0.25}} for b in boards})
    )
    launch = NodeProcess(
        [
            *LAUNCH,
            "boards:=fr,wrist",
            f"params:={files}",
            f"overrides:={overrides}",
            "respawn:=false",
        ]
    )
    probe = Probe("boards_overrides_probe")
    try:
        with ros.running(probe):
            wait_for(lambda: {"fr_board", "wrist_board"} <= running(probe), 30, "the nodes")
            for board in boards:
                request = GetParameters.Request(names=["health_period"])
                answer = probe.call(GetParameters, f"/{board}_board/get_parameters", request, 10.0)
                assert answer.values[0].double_value == 0.25, board
    finally:
        launch.stop()
