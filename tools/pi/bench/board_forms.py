"""What the Bench offers for each board: its boxes, limits and readings, from configs. No ROS."""

import math
from dataclasses import dataclass, replace
from pathlib import Path

import yaml

FORMS_FILE, CAN_FILE, ARM_FILE = "bench/boards.yaml", "can/boards.yaml", "arm/boards.yaml"
STM32, ODRIVE = "stm32", "odrive"


@dataclass(frozen=True)
class Box:
    """One number a person types.

    Example:
        Box("drive", "duty", 0.4, 0.2, 600.0, "motor2")
    """

    name: str
    unit: str
    max: float  # either way
    default: float = 0.0
    max_seconds: float = math.inf  # the longest run in which it is not zero
    motor: str = ""  # the board motor it runs, "" when the board has one

    def check(self, value):
        """ValueError when the value is no number or beyond the limit."""
        if not math.isfinite(value):
            raise ValueError(f"{self.name} is not a number")
        if abs(value) > self.max + 1e-9:
            raise ValueError(f"{self.name} is at most {self.max:g} {self.unit} either way")


@dataclass(frozen=True)
class BoardForm:
    """The form of one board. `loops`: the boxes of its loops, () when it has none.
    `fields`: {rx field of the class: unit}, what the board reports."""

    board: str
    message: str
    boxes: tuple
    seconds: float
    loops: tuple = ()
    plot: tuple = ()
    fields: tuple = ()

    def box(self, name) -> Box:
        for box in self.boxes:
            if box.name == name:
                return box
        raise ValueError(
            f"{self.board} has no {name}: it has {', '.join(b.name for b in self.boxes)}"
        )


class BoardForms:
    """Reads the forms.

    Example:
        forms = BoardForms.load(repo / "configs", max_wheel_duty=None, loops=(angle_box, speed_box))
        forms["wrist"].boxes[0].max  # 0.2
    """

    @classmethod
    def load(cls, configs, max_wheel_duty=None, loops=()) -> dict:
        """{board: BoardForm} in the order of the file. max_wheel_duty replaces the limit of the
        boards that have loops; loops: the boxes of those loops."""
        bench = cls._read(configs, FORMS_FILE)
        can = cls._read(configs, CAN_FILE)
        forms = {}
        for board in bench["boards"]:
            can_class = can["boards"][board]["class"]
            # the wheels, the wrist and the base are one class of boards, with a form each
            name = bench.get("forms", {}).get(board, can_class)
            body = bench["classes"][name]
            boxes = tuple(Box(name=n, **values) for n, values in body["boxes"].items())
            wheel = bool(body.get("loops"))
            if wheel and max_wheel_duty is not None:
                boxes = tuple(replace(b, max=max_wheel_duty) for b in boxes)
            forms[board] = BoardForm(
                board,
                body["message"],
                boxes,
                body["seconds"],
                tuple(loops) if wheel else (),
                tuple(body.get("plot", ())),
                cls._fields(can["classes"][can_class]),
            )
        return forms

    @staticmethod
    def zero_frames(configs) -> int:
        return int(BoardForms._read(configs, FORMS_FILE)["zero_frames"])

    @staticmethod
    def _read(configs, name):
        return yaml.safe_load((Path(configs) / name).read_text(encoding="utf-8"))

    @staticmethod
    def _fields(can_class) -> tuple:
        """(field, unit) of every value the class's rx frames carry."""
        return tuple(
            (field, values.get("unit", ""))
            for frame in can_class["frames"].values()
            if frame["direction"] == "rx"
            for field, values in frame["fields"].items()
        )


class ArmSigns:
    """The sign of each arm motor and ODrive axis, and the CANSimple numbers, as the arm controls
    have them (configs/arm/boards.yaml).

    Example:
        ArmSigns.load(repo / "configs").of("wrist", "motor1")  # 1.0
    """

    def __init__(self, values):
        self.odrive = {**values["odrive"], **values["timing"]}
        self._motors = {(m["board"], m["motor"]): m["sign"] for m in values["motors"].values()}
        self._axes = {a["board"]: -1.0 if a["invert"] else 1.0 for a in values["axes"].values()}

    @classmethod
    def load(cls, configs):
        return cls(BoardForms._read(configs, ARM_FILE)["arm_boards"]["ros__parameters"])

    def of(self, board, motor=""):
        """1.0 or -1.0 of a board's motor, or of its axis."""
        return float(self._axes.get(board, self._motors.get((board, motor), 1.0)))
