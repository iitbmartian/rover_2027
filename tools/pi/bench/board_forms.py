"""What the Bench pages offer for each board: its boxes, limits and readings. No ROS."""

import math
from dataclasses import dataclass
from pathlib import Path

import yaml

FORMS_FILE, CAN_FILE = "bench/boards.yaml", "can/boards.yaml"
PAGES_FILE = Path(__file__).with_name("pages.yaml")
SERVO = "servo"


@dataclass(frozen=True)
class Box:
    """One number a person types. `field` is the value of the board it fills (motor1, servo ...).

    Example:
        Box("M2", "duty", 1.0, 0.2, 600.0, "motor2")
    """

    name: str
    unit: str
    max: float
    default: float = 0.0
    max_seconds: float = math.inf  # the longest run in which it is not zero
    field: str = ""
    min: float | None = None  # None: as far the other way

    def check(self, value):
        """ValueError when the value is no number or beyond the limit."""
        if not math.isfinite(value):
            raise ValueError(f"{self.name} is not a number")
        if self.min is not None and value < self.min:
            raise ValueError(f"{self.name} is at least {self.min:g}")
        if abs(value) > self.max + 1e-9:
            both = " either way" if self.min is None else ""
            raise ValueError(f"{self.name} is at most {self.max:g} {self.unit}{both}")


@dataclass(frozen=True)
class BoardForm:
    """The form of one board. `loops`: the boxes of its loops, () when it has none.
    `fields`: {rx field of the class: unit}, what the board reports."""

    board: str
    boxes: tuple
    seconds: float
    loops: tuple = ()
    fields: tuple = ()

    def box(self, name) -> Box:
        for box in self.boxes:
            if box.name == name:
                return box
        raise ValueError(
            f"{self.board} has no {name}: it has {', '.join(b.name for b in self.boxes)}"
        )

    @property
    def together(self) -> bool:
        """True when a run needs every box: the board moves its servo with each command."""
        return any(box.field == SERVO for box in self.boxes)


class BoardForms:
    """Reads the forms.

    Example:
        forms = BoardForms.load(repo / "configs", loops=(angle_box, speed_box))
        [box.name for box in forms["wrist"].boxes]  # ["M1", "M2"]
    """

    @classmethod
    def load(cls, configs, loops=()) -> dict:
        """{board: BoardForm} in the order of the file. loops: the boxes of the wheel loops."""
        bench = cls.read(Path(configs) / FORMS_FILE)
        can = cls.read(Path(configs) / CAN_FILE)
        pages = cls.read(PAGES_FILE)
        forms = {}
        for board, name in bench["boards"].items():
            page = pages["forms"][name]
            boxes = tuple(
                cls._box(field, pages["boxes"][field], page[field])
                for field in bench["forms"][name]["boxes"]
            )
            forms[board] = BoardForm(
                board,
                boxes,
                page["seconds"],
                tuple(loops) if page.get("loops") else (),
                cls._fields(can["classes"], can["boards"][board]["class"]),
            )
        return forms

    @staticmethod
    def read(path):
        return yaml.safe_load(Path(path).read_text(encoding="utf-8"))

    @staticmethod
    def _box(field, names, limits) -> Box:
        return Box(
            names["label"],
            names["unit"],
            limits["max"],
            limits["default"],
            limits["max_seconds"],
            field,
            names.get("min"),
        )

    @classmethod
    def _fields(cls, classes, name) -> tuple:
        """(field, unit) of every value the class's rx frames carry; a class takes the frames of
        the one it extends, and leaves out those it sets to null."""
        frames, chain = {}, []
        while name:
            chain.append(classes[name])
            name = classes[name].get("extends")
        for body in reversed(chain):
            frames.update(body["frames"])
        return tuple(
            (field, values.get("unit", ""))
            for frame in frames.values()
            if frame and frame.get("direction") == "rx"
            for field, values in frame["fields"].items()
        )
