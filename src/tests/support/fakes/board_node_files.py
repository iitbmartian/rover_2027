"""The parameters and the command line of a board node of rover_can_boards, as the class files of
configs/can give them. rover_configs writes the same from configs/can/boards.yaml."""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_prefix
from configs_values import CONFIG


def board_parameters(board, ready=(), **more):
    """The parameters of <board>_board, as rover_configs writes them from configs/can/boards.yaml:
    here from the class files of configs/can."""
    node = CONFIG.node(board)
    board_class = CONFIG.can_class(node.class_name)
    reply = board_class.frame(board_class.heartbeat)
    values = {
        "board": board,
        "node_id": node.node_id,
        "rx_topic": f"can/{board}/rx",
        "tx_topic": f"can/{board}/tx",
        "health_topic": f"hw/{board}/health",
        "diagnostics_topic": "diagnostics",
        "rx_depth": 1000,
        "tx_depth": 1,
        "diagnostics_rate": 2.0,
        "health_period": 0.5,
        "heartbeat.reply": reply.name,
        "heartbeat.timeout": 0.2 if board_class.heartbeat_request else 0.5,
        f"rx.{reply.name}.type": reply.type,
        f"rx.{reply.name}.length": reply.length,
        f"rx.{reply.name}.fields": [f.name for f in reply.fields],
    }
    for field in reply.fields:
        values[f"rx.{reply.name}.field.{field.name}.offset"] = field.offset
        values[f"rx.{reply.name}.field.{field.name}.type"] = field.type
    if board_class.heartbeat_request:
        request = board_class.frame(board_class.heartbeat_request)
        values |= {
            "heartbeat.request": request.name,
            "heartbeat.period": request.period,
            "heartbeat.value_max": board_class.settings["heartbeat_value_max"],
            f"tx.{request.name}.type": request.type,
            f"tx.{request.name}.length": request.length,
        }
        for field in request.fields:
            values[f"tx.{request.name}.field.{field.name}.offset"] = field.offset
            values[f"tx.{request.name}.field.{field.name}.type"] = field.type
    if ready:
        values["status.field"] = f"{reply.name}.state"
        values["status.names"] = list(board_class.settings["state_bits"])
        values["ready.conditions"] = [rule["name"] for rule in ready]
        for rule in ready:
            values |= {f"ready.{rule['name']}.{key}": v for key, v in rule.items() if key != "name"}
    return values | more


def parameter_file(board, folder, **more):
    """The parameter file of <board>_board in `folder`, with `more` set; its path."""
    path = Path(folder) / f"{board}_board.yaml"
    block = {f"{board}_board": {"ros__parameters": board_parameters(board, **more)}}
    path.write_text(yaml.safe_dump(block))
    return str(path)


def board_argv(board, folder, **more):
    """The command line of <board>_board, with its parameters in a file of `folder`."""
    kind = "odrive_axis_node" if CONFIG.node(board).class_name == "odrive" else "stm32_board_node"
    executable = Path(get_package_prefix("rover_can_boards")) / "lib" / "rover_can_boards" / kind
    path = parameter_file(board, folder, **more)
    return [str(executable), "--ros-args", "-r", f"__node:={board}_board", "--params-file", path]
