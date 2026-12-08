"""The model and layout of one diagram: boxes on a grid and right-angled arrows between them."""

from dataclasses import dataclass

TITLE_SIZE, NOTE_SIZE, LABEL_SIZE = 15, 13, 13
TITLE_LINE, NOTE_LINE = 20, 17
PAD_X, PAD_Y, ICON = 14, 11, 24
MARGIN, ROW_GAP, STUB = 20, 34, 18
# advance widths of Arial in thousandths of the font size
NARROW = {**dict.fromkeys("ijl", 222), **dict.fromkeys(" .,:;!/\\[]ft", 278),
          **dict.fromkeys("r()-`{}", 333), **dict.fromkeys("'|", 240), '"': 355}
WIDE = {**dict.fromkeys("mM", 850), **dict.fromkeys("wW", 830), **dict.fromkeys("@%", 920),
        **dict.fromkeys("ABEKPSVXY&", 667), **dict.fromkeys("CDHNRU", 722),
        **dict.fromkeys("GOQ", 778), **dict.fromkeys("FTZ", 611),
        **dict.fromkeys("ckszvxyJ", 500), "I": 278, "L": 556}


def text_width(text, size, bold=False):
    """Width in pixels of one line, with a margin for wider system fonts."""
    units = sum(NARROW.get(c, WIDE.get(c, 556)) for c in text)
    return units * size / 1000 * (1.08 if bold else 1.03)


@dataclass
class Box:
    """One node: its words, kind and place. ``x`` and ``y`` are its centre after layout.

    Example: ``Box("lint", "check", ["1 lint"], [], col=0, row=1).size("cut")`` sets ``w`` and ``h``.
    """

    key: str
    kind: str
    title: list
    note: list
    col: float
    row: float
    width: float = 0
    icon: bool = False
    x: float = 0
    y: float = 0
    w: float = 0
    h: float = 0
    row_top: float = 0  # upper edge of the tallest box of its row

    def text_size(self):
        """Width and height of the words."""
        widths = [text_width(t, TITLE_SIZE, True) for t in self.title]
        widths += [text_width(t, NOTE_SIZE) for t in self.note]
        return max(widths), len(self.title) * TITLE_LINE + len(self.note) * NOTE_LINE

    def size(self, shape):
        """Fit the box to its words, or keep the given width."""
        wide, high = self.text_size()
        wide += ICON if self.icon else 0
        if shape == "diamond":
            # a rectangle fits inside a diamond when wide/w + high/h <= 1
            self.h = max(high * 2.1, 64)
            self.w = max(self.width, wide / (1 - high / self.h) + 12)
        else:
            self.w = max(self.width, wide + 2 * PAD_X + (10 if shape in ("pill", "bar") else 0))
            self.h = high + 2 * PAD_Y

    def side(self, name):
        """The point where an arrow leaves or enters: top, bottom, left or right."""
        return {"top": (self.x, self.y - self.h / 2), "bottom": (self.x, self.y + self.h / 2),
                "left": (self.x - self.w / 2, self.y), "right": (self.x + self.w / 2, self.y)}[name]


@dataclass
class Arrow:
    """One edge. ``route`` names its path, ``points`` holds the path after layout.

    Example: ``Arrow("lint", "unit", label="packages", route="fan").label`` is ``"packages"``.
    """

    start: str
    end: str
    label: str = ""
    route: str = "auto"
    points: tuple = ()
    label_box: tuple = ()  # left, top, width, height

    def lay(self, a, b):
        """Compute the path from box ``a`` to box ``b``."""
        route = self.route
        if route == "auto":
            route = "down" if abs(a.x - b.x) < 1 else "across" if abs(a.y - b.y) < 1 else "fan"
        if route == "down":
            self.points = (a.side("bottom"), b.side("top"))
        elif route == "across":
            sides = ("right", "left") if a.x < b.x else ("left", "right")
            self.points = (a.side(sides[0]), b.side(sides[1]))
        elif route in ("fan", "join"):
            # down, across, down; a labelled arrow turns higher to leave room for its words
            (sx, sy), (ex, ey) = a.side("bottom"), b.side("top")
            turn = min(ey, b.row_top) - (STUB * 2 if self.label else STUB)
            self.points = ((sx, sy), (sx, turn), (ex, turn), (ex, ey))
        elif route == "lane":
            (sx, sy), (ex, ey) = a.side("right"), b.side("right")
            lane = max(sx, ex) + STUB
            self.points = ((sx, sy), (lane, sy), (lane, ey), (ex, ey))
        elif route == "side-down":
            sx, sy = a.side("right" if b.x > a.x else "left")
            self.points = ((sx, sy), (b.x, sy), b.side("top"))
        elif route == "down-side":
            sx, sy = a.side("bottom")
            ex, ey = b.side("left" if b.x > a.x else "right")
            self.points = ((sx, sy), (sx, ey), (ex, ey))
        elif route == "tree":
            (sx, sy), (ex, ey) = a.side("right"), b.side("left")
            self.points = ((sx, sy), (sx + STUB, sy), (sx + STUB, ey), (ex, ey))
        else:
            raise ValueError(f"unknown route {route!r} of {self.start} to {self.end}")

    def place_label(self):
        """Put the label beside the segment that belongs to this arrow alone."""
        if not self.label:
            return
        wide, high = text_width(self.label, LABEL_SIZE) + 8, 18
        points = self.points
        if len(points) == 4 and self.route == "tree":
            (x1, y), (x2, _) = points[2], points[3]
            self.label_box = ((x1 + x2 - wide) / 2, y - high - 2, wide, high)
        elif len(points) == 4 and self.route != "lane":  # fan: beside the last vertical piece
            (x, y1), (_, y2) = points[2], points[3]
            self.label_box = (x + 4, (y1 + y2 - high) / 2 - 1, wide, high)
        elif points[0][0] == points[1][0]:  # leaves downwards
            x, y = points[0]
            self.label_box = (x + 5, y + 3, wide, high)
        else:  # leaves sideways: above the line, near its start
            x, y = points[0]
            left = x + 5 if points[1][0] > x else x - wide - 5
            self.label_box = (left, y - high - 1, wide, high)


class Chart:
    """A whole diagram read from its YAML source, laid out on construction.

    Example: ``Chart(yaml.safe_load(text), palette).height`` is the canvas height in pixels.
    """

    def __init__(self, data, palette):
        self.title = data["title"]
        self.description = data["description"]
        self.width = data["width"]
        self.columns = data["columns"]
        self.arrow_meaning = data.get("arrow", "")
        self.kinds = palette["kinds"]
        self.boxes = {key: self._box(key, spec) for key, spec in data["nodes"].items()}
        self.arrows = [Arrow(**{"start": e.pop("from"), "end": e.pop("to"), **e})
                       for e in (dict(e) for e in data.get("edges", []))]
        self.bottom = self._place_rows(data.get("gaps", {}), data.get("gap", ROW_GAP))
        for arrow in self.arrows:
            arrow.lay(self.boxes[arrow.start], self.boxes[arrow.end])
            arrow.place_label()
        self.legend = self._legend()
        self.height = round(self.legend[-1][2] + 22 if self.legend else self.bottom + MARGIN)

    def _box(self, key, spec):
        kind = self.kinds[spec["kind"]]
        note = spec.get("note", "")
        box = Box(key, spec["kind"], str(spec["text"]).split("\n"),
                  str(note).split("\n") if note else [], spec.get("col", 0), spec["row"],
                  spec.get("width", 0), "icon" in kind)
        box.size(kind["shape"])
        return box

    def _x(self, col):
        """Pixel centre of a column index. A half index lies between two columns."""
        low = int(col)
        if col == low:
            return self.columns[low]
        return self.columns[low] + (self.columns[low + 1] - self.columns[low]) * (col - low)

    def _place_rows(self, gaps, gap):
        """Set every centre and return the lowest edge. A half row lies between two rows."""
        top, centres, tops = MARGIN, {}, {}
        whole = [b for b in self.boxes.values() if b.row == int(b.row)]
        for row in sorted({b.row for b in whole}):
            top += gaps.get(row, gap) if centres else 0
            in_row = [b for b in whole if b.row == row]
            self._level([b for b in in_row if self.kinds[b.kind]["shape"] != "diamond"])
            high = max(b.h for b in in_row)
            centres[row], tops[row] = top + high / 2, top
            top += high
        for box in self.boxes.values():
            low = int(box.row)
            box.x, box.y, box.row_top = self._x(box.col), centres[low], tops[low]
            if box.row != low:
                box.y += (centres[low + 1] - centres[low]) * (box.row - low)
        return max(b.y + b.h / 2 for b in self.boxes.values())

    @staticmethod
    def _level(boxes):
        """Give the boxes of one row the same height."""
        for box in boxes:
            box.h = max(b.h for b in boxes)

    def _legend(self):
        """(kind or "arrow", left, centre height) of each legend entry, wrapped to the width."""
        used = [k for k in self.kinds if any(b.kind == k for b in self.boxes.values())]
        entries = [(k, 34 + text_width(self.kinds[k]["meaning"], LABEL_SIZE)) for k in used]
        if self.arrow_meaning:
            entries.append(("arrow", 34 + text_width(self.arrow_meaning, LABEL_SIZE)))
        if len(entries) < 2:
            return []  # one kind needs no key
        placed, left, y = [], MARGIN, self.bottom + 34
        for name, wide in entries:
            if left + wide > self.width - MARGIN:
                left, y = MARGIN, y + 24
            placed.append((name, left, y))
            left += wide + 22
        return placed
