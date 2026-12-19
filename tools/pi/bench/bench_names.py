"""The names the clients of the Bench use, from configs. No ROS."""

from dataclasses import dataclass
from pathlib import Path

import yaml

FORMS_FILE, CAN_FILE = "bench/boards.yaml", "can/boards.yaml"


@dataclass(frozen=True)
class BenchNames:
    """The action and the service of the bench node, and the topics of a board; `{board}` of the
    last two is the board.

    Example:
        names = BenchNames.load(repo / "configs")
        names.state_of("br")  # "hw/br/state"
    """

    run_action: str
    stop_all_service: str
    state: str
    health: str

    @classmethod
    def load(cls, configs) -> "BenchNames":
        node = cls._read(configs, FORMS_FILE)["node"]
        topics = cls._read(configs, CAN_FILE)["defaults"]["topics"]
        return cls(node["run_action"], node["stop_all_service"], topics["state"], topics["health"])

    def state_of(self, board) -> str:
        return self.state.replace("{board}", board)

    def health_of(self, board) -> str:
        return self.health.replace("{board}", board)

    @staticmethod
    def _read(configs, name):
        return yaml.safe_load((Path(configs) / name).read_text(encoding="utf-8"))
