"""Case books of the ODrive boards: what today's nodes make of frames, and of commands, as data.

A book is the YAML of one board in support/board_cases: the cases of its class (odrive.yaml)
followed by the cases of the board itself (shoulder.yaml, elbow.yaml). A receive case is a frame in
and the values out by name, a send case is a command in and the frame bytes out. The `views` of a
book name the field each of those values becomes in the new board messages (OdriveBoardState and
OdriveBoardCommand), so the same book proves the new code. The STM32 boards have no book: their
bytes are in frame_examples.yaml of the rover_configs tests.

Example:
    >>> book = BoardCaseBook.of("shoulder")
    >>> book.node_id
    6
    >>> case = book.rx[0]
    >>> case.id, case.type, case.data.hex()
    ('heartbeat_closed_loop_is_ready', 1, '000000000800')
    >>> book.new_name("ArmCommand.pos")
    'input_position'
"""

from dataclasses import dataclass, field
from pathlib import Path

import yaml

FOLDER = Path(__file__).resolve().parents[1] / "board_cases"
BOARDS = ("shoulder", "elbow")


def frame_bytes(text):
    """The bytes of a hex string with spaces allowed; "" is no byte."""
    return bytes.fromhex(str(text).replace(" ", ""))


def _resolved(value, board):
    """`value` with `$board` replaced by the board's name, in nested lists and maps."""
    if isinstance(value, dict):
        return {k: _resolved(v, board) for k, v in value.items()}
    if isinstance(value, list):
        return [_resolved(v, board) for v in value]
    return board if value == "$board" else value


@dataclass(frozen=True)
class RxCase:
    """A frame received from the board and what comes out of it, by message and field name."""

    id: str
    type: int
    data: bytes
    stamp: tuple
    expect: dict  # {message name: [{field: value}, ...]}, {} for a frame that gives nothing
    note: str = ""


@dataclass(frozen=True)
class FrameOut:
    """A frame the board is sent: its type and data bytes."""

    type: int
    data: bytes


@dataclass(frozen=True)
class TxCase:
    """A command and the frames it gives. `expect` empty: the command is refused."""

    id: str
    command: dict
    expect: tuple  # of FrameOut
    only: tuple = ()  # types looked at; empty: every frame the node sends
    status: str = ""  # what the board's axis says meanwhile (ODrive): none, ready
    wait: float = 0.0  # s to wait before the command
    first_frames: int = 0  # no command: the first frames the node sends by itself
    note: str = ""


@dataclass(frozen=True)
class BoardCaseBook:
    """The cases of one board, in the order they run on one node."""

    board: str
    node_id: int
    views: dict
    rx: tuple = field(default_factory=tuple)
    tx: tuple = field(default_factory=tuple)

    @classmethod
    def of(cls, board):
        """The book of a board of BOARDS. Raises FileNotFoundError for another name."""
        own = yaml.safe_load((FOLDER / f"{board}.yaml").read_text(encoding="utf-8"))
        board_class = own["class"]
        shared = {}
        if board_class != board:
            shared = yaml.safe_load((FOLDER / f"{board_class}.yaml").read_text(encoding="utf-8"))
        rx = [*(shared.get("rx") or []), *(own.get("rx") or [])]
        tx = [*(shared.get("tx") or []), *(own.get("tx") or [])]
        views = {**(shared.get("views") or {}), **(own.get("views") or {})}
        return cls(
            board,
            own.get("node_id", 0),
            views,
            tuple(cls._rx(c, board) for c in rx),
            tuple(cls._tx(c) for c in tx),
        )

    @staticmethod
    def _rx(case, board):
        return RxCase(
            case["id"],
            case["type"],
            frame_bytes(case["data"]),
            tuple(case.get("stamp", (0, 0))),
            _resolved(case["expect"], board) or {},
            case.get("note", ""),
        )

    @staticmethod
    def _tx(case):
        return TxCase(
            case["id"],
            dict(case.get("command") or {}),
            tuple(FrameOut(f["type"], frame_bytes(f["data"])) for f in case["expect"]),
            tuple(case.get("only", ())),
            case.get("status", ""),
            float(case.get("wait", 0.0)),
            int(case.get("first_frames", 0)),
            case.get("note", ""),
        )

    def new_name(self, today):
        """The field of the new messages that a value of today's messages becomes."""
        return self.views[today]


def case_file(name):
    """The cases of support/board_cases/<name>.yaml (heartbeats, chains) as read from YAML."""
    return yaml.safe_load((FOLDER / f"{name}.yaml").read_text(encoding="utf-8"))
