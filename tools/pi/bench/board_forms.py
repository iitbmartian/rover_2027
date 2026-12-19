"""What the Bench shows for each board: its boxes, limits and readings, from configs. No ROS.

The bench node (rover_bench) reads the same file and checks the limits; the clients draw them."""

import math
from dataclasses import dataclass, replace
from pathlib import Path

import yaml

FORMS_FILE, CAN_FILE, BUSES_FILE = "bench/boards.yaml", "can/boards.yaml", "can/buses.yaml"
ODRIVE = "odrive"  # the message of an ODrive axis
BOX_KEYS = ("unit", "max", "default")  # what a client shows of a box


@dataclass(frozen=True)
class Box:
    """One number a person types.

    The name is the field of the command message it fills: motor1 or motor2 (their duty) of an
    STM32 board, input_velocity of an ODrive axis.

    Example:
        Box("motor2", "duty", 0.4, 0.2)
    """

    name: str
    unit: str
    max: float  # either way
    default: float = 0.0

    def check(self, value):
        """ValueError when the value is no number or beyond the limit."""
        if not math.isfinite(value):
            raise ValueError(f"{self.name} is not a number")
        if abs(value) > self.max + 1e-9:
            raise ValueError(f"{self.name} is at most {self.max:g} {self.unit} either way")


@dataclass(frozen=True)
class BoardForm:
    """The form of one board. `plot`: raw state fields to draw. `fields`: (rx field of the class,
    unit), what the board reports. `check_id`: the bus id of its sensor check, None without one."""

    board: str
    message: str
    boxes: tuple
    seconds: float
    plot: tuple = ()
    fields: tuple = ()
    check_id: int | None = None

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
        forms = BoardForms.load(repo / "configs", max_duty=None)
        forms["wrist"].boxes[0].max  # 0.2
    """

    @classmethod
    def load(cls, configs, max_duty=None) -> dict:
        """{board: BoardForm} in the order of the file. max_duty lowers the limit of every duty box
        above it."""
        bench = cls._read(configs, FORMS_FILE)
        can = cls._read(configs, CAN_FILE)
        shift = int(cls._read(configs, BUSES_FILE)["id_shift"])
        forms = {}
        for board in bench["boards"]:
            name = can["boards"][board]["class"]
            body = bench["classes"][name]
            boxes = tuple(
                cls._capped(Box(n, **{k: v[k] for k in BOX_KEYS if k in v}), max_duty)
                for n, v in body["boxes"].items()
            )
            check = body.get("sensor_check")
            forms[board] = BoardForm(
                board,
                body["message"],
                boxes,
                body["seconds"],
                tuple(body.get("plot", ())),
                cls._fields(can["classes"][name]),
                None if check is None else int(can["boards"][board]["node_id"]) << shift | check,
            )
        return forms

    @staticmethod
    def _capped(box, max_duty):
        if max_duty is None or box.unit != "duty" or box.max <= max_duty:
            return box
        return replace(box, max=max_duty, default=min(box.default, max_duty))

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
