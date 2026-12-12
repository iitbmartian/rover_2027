"""One board's sensor node as a process: board_sensor_node named <board>_sensor, with the block of
its class from this package's settings file and the values configs/ gives the board. Those values
are written here from configs/, the way rover_configs writes them for the launch, so a test names
every parameter the node gets."""

import tempfile
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from configs_values import CONFIG, merged
from rover_configs.node_parameters import layout
from rover_test_utils import NodeProcess

SHARE = Path(get_package_share_directory("rover_sensors"))
PROGRAM = Path(get_package_prefix("rover_sensors")) / "lib" / "rover_sensors" / "board_sensor_node"
SETTINGS = {
    "wheel": "wheels.yaml",
    "wrist": "arm.yaml",
    "base": "arm.yaml",
    "gripper": "arm.yaml",
    "odrive": "arm.yaml",
}
READINGS = {"wrist": ("feedback",), "base": ("feedback", "limit"), "gripper": ("feedback",)}


class BoardNode:
    """The parameter file and command line of one board's sensor node.

    Example:
        node = BoardNode("fr")
        with node.process(config_hash=1234):
            ...                                  # fr_sensor reads can/fr/rx
    """

    def __init__(self, board, **values):
        """values: laid over what configs/ gives the board, before the file is written."""
        self.board = board
        self.name = f"{board}_sensor"
        self.board_class = CONFIG.node(board).class_name
        self.file = self._write(merged(self._settings(), merged(self.configs(), values)))

    def configs(self):
        """{parameter: value} configs/ gives the node."""
        node = CONFIG.node(self.board)
        can_class = CONFIG.can_class(self.board_class)
        found = {
            "class": self.board_class,
            "device": self.board,
            "node_id": node.node_id,
            "id_shift": CONFIG.id_shift,
        }
        if self.board_class == "wheel":
            found["protocol_version"] = can_class.settings["protocol_version"]
            found["state_bits"] = dict(can_class.settings["state_bits"])
            for frame in ("sensors", "limit", "heartbeat_reply"):
                found[frame] = layout(can_class.frame(frame))
        elif self.board_class == "odrive":
            boards = [n.name for n in CONFIG.nodes_of("odrive")]
            found["axis"] = boards.index(self.board) + 1
            found["heartbeat_timeout"] = can_class.frame("heartbeat").timeout
            found["heartbeat"] = layout(can_class.frame("heartbeat"), length=False)
            for key in ("closed_loop_state", "success_result"):
                found[key] = can_class.settings[key]
        else:
            for frame in READINGS[self.board_class]:
                found[frame] = layout(can_class.frame(frame))
            if self.board_class == "gripper":
                found["start"] = {"readings_timeout": can_class.frame("feedback").timeout}
        return found

    def argv(self, *files, **params):
        """The command line: the node's file, then `files`, then `params` one by one."""
        out = [str(PROGRAM), "--ros-args", "-r", f"__node:={self.name}"]
        for path in (self.file, *files):
            out += ["--params-file", str(path)]
        for name, value in params.items():
            out += ["-p", f"{name}:={value}"]
        return out

    def process(self, *files, **params):
        return NodeProcess(self.argv(*files, **params))

    def _settings(self):
        """The block of the node's class in the settings file of this package."""
        tree = yaml.safe_load((SHARE / "config" / SETTINGS[self.board_class]).read_text())
        return tree[f"{self.board_class}_sensor"]["ros__parameters"]

    def _write(self, values):
        out = Path(tempfile.mkdtemp(prefix="board_node_")) / f"{self.name}.yaml"
        out.write_text(yaml.safe_dump({self.name: {"ros__parameters": values}}, sort_keys=False))
        return out
