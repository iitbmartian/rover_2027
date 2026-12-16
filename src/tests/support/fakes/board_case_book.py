"""Case books of the CAN boards: what today's nodes make of frames, and of commands, as data.

A book is the YAML of one board in support/board_cases: the cases of its class (wheel.yaml,
odrive.yaml) followed by the cases of the board itself. In a wheel book $hash stands for the board's
config_hash as two little endian bytes, and a steering case can give the frames of a board whose
steering motor directions.yaml inverts (`expect_inverted`). A receive case is a frame in and the
values out by name, a send case is a command in and the frame bytes out. The `views` of a book
name the field each of today's values becomes in the new board messages (Stm32BoardState and its
kin), so the same book proves the new code later.

Example:
    >>> book = BoardCaseBook.of("fr")
    >>> book.node_id, book.board_class
    (1, 'wheel')
    >>> case = book.rx[0]
    >>> case.id, case.type, case.data.hex()
    ('sensors_values', 4, '7d00ceff2c1a8813')
    >>> book.new_name("WheelBoardState.drive_velocity")
    'motor2.velocity'
"""

from dataclasses import dataclass, field
from pathlib import Path

import yaml

FOLDER = Path(__file__).resolve().parents[1] / "board_cases"
BOARDS = ("fr", "fl", "br", "bl", "wrist", "base", "shoulder", "elbow")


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


def _hashed(text, meta):
    """`text` with $hash1 and $hash replaced by the little endian bytes of the board's
    config_hash plus one and of the hash itself."""
    if "config_hash" not in meta:
        return text
    return text.replace("$hash1", _le(meta["config_hash"] + 1)).replace(
        "$hash", _le(meta["config_hash"])
    )


def _le(number):
    return number.to_bytes(2, "little").hex()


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
    board_class: str
    node_id: int
    meta: dict
    views: dict
    rx: tuple = field(default_factory=tuple)
    tx: tuple = field(default_factory=tuple)

    @classmethod
    def of(cls, board, inverted=True):
        """The book of a board of BOARDS. Raises FileNotFoundError for another name. `inverted`
        False gives the frames of the cases without the inversion of today's steering motors."""
        own = yaml.safe_load((FOLDER / f"{board}.yaml").read_text(encoding="utf-8"))
        board_class = own["class"]
        shared = {}
        if board_class != board:
            shared = yaml.safe_load((FOLDER / f"{board_class}.yaml").read_text(encoding="utf-8"))
        rx = [*(shared.get("rx") or []), *(own.get("rx") or [])]
        tx = [*(shared.get("tx") or []), *(own.get("tx") or [])]
        views = {**(shared.get("views") or {}), **(own.get("views") or {})}
        meta = {k: v for k, v in own.items() if k not in ("rx", "tx", "views", "board", "class")}
        return cls(
            board,
            board_class,
            own.get("node_id", 0),
            meta,
            views,
            tuple(cls._rx(c, board, meta) for c in rx),
            tuple(cls._tx(c, meta, inverted) for c in tx),
        )

    @staticmethod
    def _rx(case, board, meta):
        return RxCase(
            case["id"],
            case["type"],
            frame_bytes(_hashed(str(case["data"]), meta)),
            tuple(case.get("stamp", (0, 0))),
            _resolved(case["expect"], board) or {},
            case.get("note", ""),
        )

    @staticmethod
    def _tx(case, meta, inverted=True):
        flipped = inverted and meta.get("steer_invert") and "expect_inverted" in case
        frames = case["expect_inverted"] if flipped else case["expect"]
        return TxCase(
            case["id"],
            dict(case.get("command") or {}),
            tuple(FrameOut(f["type"], frame_bytes(f["data"])) for f in frames),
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
