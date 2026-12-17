"""The parameters and the command line of a board node of rover_can_boards, from the files that
rover_configs writes out of configs/can/boards.yaml."""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_prefix
from configs_values import CONFIG, node_values
from rover_configs.board_node_parameters import BoardNodeParameters


def board_parameters(board, **more):
    """The parameters of <board>_board as rover_configs gives them, with `more` set over them.

    The config_hash of a wheel is left to the launch, so ready.configuration.equals is not here.
    """
    values = node_values(f"{board}_board")
    assert values, f"rover_configs writes no file for {board}_board"
    return {**values, **more}


def parameter_file(board, folder, **more):
    """The parameter file of <board>_board in `folder`, with `more` set; its path."""
    path = Path(folder) / f"{board}_board.yaml"
    block = {f"{board}_board": {"ros__parameters": board_parameters(board, **more)}}
    path.write_text(yaml.safe_dump(block))
    return str(path)


def board_argv(board, folder, **more):
    """The command line of <board>_board, with its parameters in a file of `folder`."""
    program = BoardNodeParameters(CONFIG).program_of(board)
    executable = Path(get_package_prefix("rover_can_boards")) / "lib" / "rover_can_boards" / program
    path = parameter_file(board, folder, **more)
    return [str(executable), "--ros-args", "-r", f"__node:={board}_board", "--params-file", path]
